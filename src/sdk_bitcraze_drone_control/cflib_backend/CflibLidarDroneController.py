"""A Crazyflie with a Multi-ranger and a Z-ranger, flying on the position from the walls.

The drone flies itself, with its own Kalman estimator and PID controller (LidarFirmware).
This computer only feeds the Kalman with the position measured from the walls
(ExternalPositionFeeder, in a thread of its own) and sends targets to the drone's
high-level commander, which turns each of them into a smooth trajectory. Positions are
in the room frame (see Room), and the drone never turns: the walls give its position
only while it faces +x.

prepare() finds where the drone stands (LidarStartPosition), resets the Kalman there,
starts the feeder and arms the motors. It raises, saying why, when the walls do not give
a certain start position or the Kalman does not settle on it. The feeder keeps running
after landing, so the drone may take off again without being prepared.

The high-level commander returns at once, but Drone expects every command to block until
it is done, so each command waits (FlightCommandWait) for its trajectory to end. goto()
then waits a little longer, until the drone has arrived at its target. stop() ends the
command running and holds the drone where it is.

If the walls are lost in the air, the Kalman drifts on the IMU alone. The drone may be
hovering between two commands, with nothing else watching it, so the feeder's thread
lands it at once; every flight command then raises until land() is called.
"""

from cflib.crazyflie.high_level_commander import HighLevelCommander
from cflib.crazyflie.log import LogConfig

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneController import CflibDroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.ExternalPositionFeeder import (
    ExternalPositionFeeder,
)
from sdk_bitcraze_drone_control.cflib_backend.FlightCommandWait import FlightCommandWait
from sdk_bitcraze_drone_control.cflib_backend.LidarFirmware import (
    FLOOR_HEIGHT,
    YAW_FACING_X,
    apply_firmware_settings,
    check_firmware_parameters,
    check_required_decks,
    reset_kalman_at,
    start_ranges_log,
)
from sdk_bitcraze_drone_control.cflib_backend.LidarStartPosition import (
    collect_ground_packets,
    wait_until_settled_at,
)
from sdk_bitcraze_drone_control.cflib_backend.Room import Room
from sdk_bitcraze_drone_control.cflib_backend.WallPosition import WallPosition, visible_walls
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings

FLIGHT_SPEED_METRES_PER_SECOND = 0.3
SHORTEST_MOVE_SECONDS = 1.0
ARRIVAL_TOLERANCE_METRES = 0.05
ARRIVAL_TIMEOUT_SECONDS = 2.0
STOPPING_SECONDS = 0.5
LANDING_MARGIN_SECONDS = 0.5
EMERGENCY_LANDING_SECONDS = 2.0


def travel_seconds(distance_metres: float) -> float:
    return max(distance_metres / FLIGHT_SPEED_METRES_PER_SECOND, SHORTEST_MOVE_SECONDS)


class CflibLidarDroneController(CflibDroneController):
    def __init__(self, info: CflibDroneInfo, room: Room):
        super().__init__(info)
        self._wall_position = WallPosition(room)
        self._feeder: ExternalPositionFeeder | None = None
        self._ranges_log: LogConfig | None = None
        self._command_wait = FlightCommandWait(info.id)
        self._flying = False
        self._landing = False

    def connect(self, timeout: float) -> None:
        super().connect(timeout)
        try:
            self._set_up_firmware()
        except BaseException:
            self.disconnect()
            raise

    def disconnect(self) -> None:
        if self._feeder is not None:
            self._feeder.stop()
        if self._ranges_log is not None:
            self._ranges_log.stop()
            self._ranges_log = None
        super().disconnect()

    def prepare(self) -> bool:
        if not self.is_connected():
            return False
        feeder = self._require_feeder()
        feeder.stop()
        start = self._find_start_position(feeder)
        reset_kalman_at(self._cf, start.x, start.y)
        feeder.start()
        if not wait_until_settled_at(start, self.get_position):
            raise RuntimeError(f"{self._info.id}: the position did not settle at {start}")
        return super().prepare()

    def takeoff(self, height: float) -> None:
        self._command_wait.begin_command()
        if (lost_reason := self._require_feeder().lost_reason) is not None:
            raise RuntimeError(f"{self._info.id}: takeoff refused, {lost_reason}")
        self._flying, self._landing = True, False
        duration = travel_seconds(height)
        self._commander.takeoff(height, duration)
        self._command_wait.wait(duration)

    def goto(self, position: Position) -> None:
        self._command_wait.begin_command()
        duration = travel_seconds(self.get_position().distance_to(position))
        self._commander.go_to(position.x, position.y, position.z, YAW_FACING_X, duration)
        trajectory_ended = self._command_wait.wait(duration)
        if trajectory_ended:
            self._command_wait.wait(
                ARRIVAL_TIMEOUT_SECONDS, until=lambda: self._has_arrived_at(position)
            )

    def rotate(self, yaw: float) -> None:
        raise NotImplementedError("the walls give the position only while the drone faces +x")

    def land(self) -> None:
        self._command_wait.begin_landing()
        self._landing = True
        duration = travel_seconds(self.get_position().z)
        self._commander.land(FLOOR_HEIGHT, duration)
        self._command_wait.wait(duration + LANDING_MARGIN_SECONDS, raise_on_abort=False)
        self._commander.stop()
        self._flying = self._landing = False
        self._command_wait.clear_abort()

    def stop(self) -> None:
        self._command_wait.interrupt()
        if self._flying and not self._landing:
            here = self.get_position()
            self._commander.go_to(here.x, here.y, here.z, YAW_FACING_X, STOPPING_SECONDS)

    def get_readings(self) -> SensorReadings:
        readings = super().get_readings()
        if self._feeder is not None and (packet := self._feeder.latest_ranges_packet()):
            readings.ranges = visible_walls(packet)
        return readings

    @property
    def _commander(self) -> HighLevelCommander:
        return self._cf.high_level_commander

    def _set_up_firmware(self) -> None:
        sync_crazyflie = self._scf
        assert sync_crazyflie is not None, "super().connect() opens the link"
        sync_crazyflie.wait_for_params()
        check_required_decks(self._cf, self._info.id)
        check_firmware_parameters(self._cf, self._info.id)
        apply_firmware_settings(self._cf)
        self._feeder = ExternalPositionFeeder(
            self._cf, self._wall_position, self._land_because_walls_are_lost
        )
        self._ranges_log = start_ranges_log(self._cf, self._feeder.receive_ranges_packet)

    def _require_feeder(self) -> ExternalPositionFeeder:
        if self._feeder is None:
            raise ConnectionError(f"{self._info.id}: not connected")
        return self._feeder

    def _find_start_position(self, feeder: ExternalPositionFeeder) -> Position:
        ground_packets = collect_ground_packets(feeder)
        try:
            x, y = self._wall_position.find_start_position(ground_packets)
        except ValueError as error:
            raise RuntimeError(f"{self._info.id}: no start position: {error}") from error
        return Position(x, y, FLOOR_HEIGHT)

    def _has_arrived_at(self, target: Position) -> bool:
        return self.get_position().distance_to(target) <= ARRIVAL_TOLERANCE_METRES

    def _land_because_walls_are_lost(self, reason: str) -> None:
        if self._flying and not self._landing:
            self._command_wait.abort(reason)
            self._landing = True
            self._commander.land(FLOOR_HEIGHT, EMERGENCY_LANDING_SECONDS)
