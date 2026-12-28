"""A Crazyflie with a Multi-ranger and a Z-ranger, holding its place against the walls.

This is the regulator of experiments/wall_square.py moved into the SDK. The drone only
holds its tilt and its height above the floor; 50 times a second this computer sends it
the roll and pitch that keep it at a hold point (SetpointLoop). The position comes from
the change of the distance to the walls (WallPosition), predicted between the late wall
readings from the tilt (AxisObserver) and steered by WallRegulator. Positions are in the
room frame (see Room); the drone never turns, the walls give its position only while it
faces +x.

prepare() checks the battery and computes the trim from the drone's tilt on the ground
(GroundTrim). takeoff() climbs, takes the reference walls in the first moment of the
hover (on the ground the sensors see the floor) and waits SETTLE_SECONDS for the drone
to calm down. goto() moves the hold point to the target at a slow, steady speed
(MotionProfile) and waits for the drone to arrive. stop() freezes the hold point.

A hard fault (too tilted, too high, no data) cuts the motors; a soft one (a wall or the
ceiling too close, an empty battery, too far from the hold point, no reference walls)
lands (FlightSafety). Every flight command then raises until land() is called.
"""

import math
import time

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneController import CflibDroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.FlightCommandWait import FlightCommandWait
from sdk_bitcraze_drone_control.cflib_backend.lidar.FlightSafety import MIN_WALL_METRES
from sdk_bitcraze_drone_control.cflib_backend.lidar.GroundTrim import Trim, trim_from_ground_tilt
from sdk_bitcraze_drone_control.cflib_backend.lidar.LidarLogs import LidarLogs
from sdk_bitcraze_drone_control.cflib_backend.lidar.Room import Room
from sdk_bitcraze_drone_control.cflib_backend.lidar.SetpointLoop import (
    CLIMB_SECONDS_PER_METRE,
    LANDING_TIMEOUT_SECONDS,
    REFERENCE_SECONDS,
    SetpointLoop,
)
from sdk_bitcraze_drone_control.cflib_backend.lidar.WallPosition import WallPosition, visible_walls
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings

REQUIRED_DECKS = ("bcMultiranger", "bcZRanger2")
MIN_TAKEOFF_BATTERY_VOLTS = 3.3
GROUND_TILT_SECONDS = 0.5
POLL_SECONDS = 0.02
ARMING_SECONDS = 1.0
SETTLE_SECONDS = 4.0
WAITING_MARGIN_SECONDS = 2.0
MIN_DISTANCE_FROM_WALLS_METRES = MIN_WALL_METRES + 0.15
MIN_TARGET_HEIGHT_METRES = 0.2
ARRIVAL_TOLERANCE_METRES = 0.10
ARRIVAL_TIMEOUT_SECONDS = 3.0


class CflibLidarDroneController(CflibDroneController):
    def __init__(self, info: CflibDroneInfo, room: Room):
        super().__init__(info)
        self._room = room
        self._wall_position = WallPosition(room)
        self._logs = LidarLogs()
        self._command_wait = FlightCommandWait(info.id)
        self._trim: Trim | None = None
        self._loop: SetpointLoop | None = None
        self._last_known_x = self._last_known_y = math.nan

    def connect(self, timeout: float) -> None:
        super().connect(timeout)
        try:
            self._start_lidar_logs(timeout)
        except BaseException:
            self.disconnect()
            raise

    def disconnect(self) -> None:
        self._logs.stop()
        super().disconnect()

    def prepare(self) -> bool:
        if not self.is_connected():
            return False
        flight_state, _ = self._logs.flight_state()
        if (battery_volts := flight_state["pm.vbat"]) < MIN_TAKEOFF_BATTERY_VOLTS:
            raise RuntimeError(f"{self._info.id}: battery too low, {battery_volts:.2f} V")
        try:
            self._trim = trim_from_ground_tilt(*self._measure_ground_tilt())
        except ValueError as error:
            raise RuntimeError(f"{self._info.id}: {error}") from error
        return True

    def takeoff(self, height: float) -> None:
        self._command_wait.begin_command()
        if self._trim is None:
            raise RuntimeError(f"{self._info.id}: takeoff refused, run prepare() first")
        if self._loop is not None and self._loop.is_running():
            raise RuntimeError(f"{self._info.id}: takeoff refused, already flying")
        self._cf.supervisor.send_arming_request(True)
        time.sleep(ARMING_SECONDS)
        loop = SetpointLoop(
            self._cf, self._logs, self._wall_position, self._trim, self._command_wait.abort
        )
        self._loop = loop
        loop.start(height)
        reference_seconds = CLIMB_SECONDS_PER_METRE * height + REFERENCE_SECONDS
        if self._command_wait.wait(
            reference_seconds + WAITING_MARGIN_SECONDS, until=loop.has_reference
        ):
            self._command_wait.wait(SETTLE_SECONDS)

    def goto(self, position: Position) -> None:
        self._command_wait.begin_command()
        self._check_target(position)
        travel_seconds = self._flying_loop().move_to(position)
        if self._command_wait.wait(travel_seconds):
            self._command_wait.wait(
                ARRIVAL_TIMEOUT_SECONDS, until=lambda: self._has_arrived_at(position)
            )

    def rotate(self, yaw: float) -> None:
        raise NotImplementedError("the walls give the position only while the drone faces +x")

    def land(self) -> None:
        self._command_wait.begin_landing()
        loop = self._loop
        if loop is not None and loop.is_running():
            loop.land()
            descent_seconds = CLIMB_SECONDS_PER_METRE * self.get_position().z
            self._command_wait.wait(
                LANDING_TIMEOUT_SECONDS + descent_seconds + WAITING_MARGIN_SECONDS,
                until=lambda: not loop.is_running(),
                raise_on_abort=False,
            )
        self._command_wait.clear_abort()

    def stop(self) -> None:
        self._command_wait.interrupt()
        if self._loop is not None:
            self._loop.stay()

    def get_readings(self) -> SensorReadings:
        readings = super().get_readings()
        readings.position = self._room_position()
        if (packet := self._logs.latest_ranges_packet()) is not None:
            readings.ranges = visible_walls(packet)
        return readings

    def _start_lidar_logs(self, timeout: float) -> None:
        sync_crazyflie = self._scf
        assert sync_crazyflie is not None, "super().connect() opens the link"
        sync_crazyflie.wait_for_params()
        missing_decks = [
            deck for deck in REQUIRED_DECKS if int(self._cf.param.get_value(f"deck.{deck}")) != 1
        ]
        if missing_decks:
            raise ConnectionError(f"{self._info.id}: no deck {', '.join(missing_decks)}")
        self._logs.start(self._cf)
        if not self._logs.wait_for_first_packets(timeout):
            raise TimeoutError(f"{self._info.id}: no Multi-ranger data within {timeout} s")

    def _measure_ground_tilt(self) -> tuple[float, float]:
        roll_samples, pitch_samples = [], []
        deadline = time.monotonic() + GROUND_TILT_SECONDS
        while time.monotonic() < deadline:
            flight_state, _ = self._logs.flight_state()
            roll_samples.append(flight_state["stabilizer.roll"])
            pitch_samples.append(flight_state["stabilizer.pitch"])
            time.sleep(POLL_SECONDS)
        return sum(roll_samples) / len(roll_samples), sum(pitch_samples) / len(pitch_samples)

    def _flying_loop(self) -> SetpointLoop:
        if self._loop is None or not self._loop.is_running():
            raise RuntimeError(f"{self._info.id}: not flying")
        return self._loop

    def _check_target(self, target: Position) -> None:
        margin = MIN_DISTANCE_FROM_WALLS_METRES
        inside_room = (
            margin <= target.x <= self._room.length - margin
            and margin <= target.y <= self._room.width - margin
        )
        if not inside_room or target.z < MIN_TARGET_HEIGHT_METRES:
            raise ValueError(
                f"{self._info.id}: {target} is too close to a wall or the floor,"
                f" keep {margin:.2f} m from the walls and fly at least"
                f" {MIN_TARGET_HEIGHT_METRES} m high"
            )

    def _has_arrived_at(self, target: Position) -> bool:
        return self.get_position().distance_to(target) <= ARRIVAL_TOLERANCE_METRES

    def _room_position(self) -> Position:
        flight_state, _ = self._logs.flight_state()
        if self._loop is not None and (hold_point := self._loop.hold_point_position()):
            measured_x, measured_y = self._loop.position()
            self._last_known_x = hold_point.x if measured_x is None else measured_x
            self._last_known_y = hold_point.y if measured_y is None else measured_y
        height = flight_state.get("stateEstimate.z", 0.0)
        return Position(self._last_known_x, self._last_known_y, height)
