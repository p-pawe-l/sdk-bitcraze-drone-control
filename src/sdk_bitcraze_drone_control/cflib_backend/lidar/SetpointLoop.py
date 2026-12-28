import threading
import time
from collections.abc import Callable

from cflib.crazyflie import Crazyflie

from sdk_bitcraze_drone_control.cflib_backend.lidar.FlightSafety import (
    DroneMustLand,
    check_for_landing,
    check_for_motor_cut,
)
from sdk_bitcraze_drone_control.cflib_backend.lidar.GroundTrim import Trim
from sdk_bitcraze_drone_control.cflib_backend.lidar.HoldPoint import HoldPoint
from sdk_bitcraze_drone_control.cflib_backend.lidar.LidarLogs import LidarLogs
from sdk_bitcraze_drone_control.cflib_backend.lidar.WallHold import Correction, WallHold
from sdk_bitcraze_drone_control.cflib_backend.lidar.WallPosition import (
    SIDES,
    WallPosition,
    wall_distance,
)
from sdk_bitcraze_drone_control.data_model.Position import Position

SETPOINT_PERIOD_SECONDS = 0.02
CLIMB_SECONDS_PER_METRE = 1.0 / 0.3
LOWEST_TAKEOFF_HEIGHT_METRES = 0.05
REFERENCE_SECONDS = 0.2
LANDING_HEIGHT_METRES = 0.02
LANDING_TIMEOUT_SECONDS = 4.0
LANDED_Z_RANGER_MILLIMETRES = 50
LANDED_HEIGHT_METRES = 0.12
NO_YAW_RATE = 0.0


class SetpointLoop:
    def __init__(
        self,
        crazyflie: Crazyflie,
        logs: LidarLogs,
        wall_position: WallPosition,
        trim: Trim,
        on_fault: Callable[[str], None],
    ) -> None:
        self._crazyflie = crazyflie
        self._logs = logs
        self._wall_position = wall_position
        self._trim = trim
        self._on_fault = on_fault
        self._lock = threading.Lock()
        self._hold_point: HoldPoint | None = None
        self._wall_hold: WallHold | None = None
        self._flight_height = 0.0
        self._landing_requested = threading.Event()
        self._reference_taken = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self, height: float) -> None:
        self._flight_height = height
        self._thread = threading.Thread(target=self._fly, name="lidar-setpoints", daemon=True)
        self._thread.start()

    def has_reference(self) -> bool:
        return self._reference_taken.is_set()

    def move_to(self, destination: Position) -> float:
        with self._lock:
            if self._hold_point is None:
                raise RuntimeError("the drone has no reference position yet")
            self._flight_height = max(self._flight_height, destination.z)
            return self._hold_point.move_to(destination, time.monotonic())

    def stay(self) -> None:
        with self._lock:
            if self._hold_point is not None:
                self._hold_point.stay(time.monotonic())

    def land(self) -> None:
        self._landing_requested.set()

    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def position(self) -> tuple[float | None, float | None]:
        with self._lock:
            return (None, None) if self._wall_hold is None else self._wall_hold.position()

    def hold_point_position(self) -> Position | None:
        with self._lock:
            if self._hold_point is None:
                return None
            return self._hold_point.position_at(time.monotonic())

    def _fly(self) -> None:
        try:
            self._fly_until_landing()
            self._descend()
        except Exception as fault:
            self._on_fault(f"motors cut: {fault}")
        finally:
            self._cut_motors()

    def _fly_until_landing(self) -> None:
        try:
            self._climb()
            self._take_reference()
            self._hover_until_landing_requested()
        except DroneMustLand as fault:
            self._on_fault(f"landing: {fault}")

    def _climb(self) -> None:
        climb_seconds = CLIMB_SECONDS_PER_METRE * self._flight_height
        start = time.monotonic()
        while (elapsed := time.monotonic() - start) < climb_seconds:
            height = self._flight_height * elapsed / climb_seconds
            self._send(max(height, LOWEST_TAKEOFF_HEIGHT_METRES), correct=False)

    def _take_reference(self) -> None:
        self._logs.take_new_ranges_packets()
        start = time.monotonic()
        while time.monotonic() - start < REFERENCE_SECONDS:
            self._send(self._flight_height, correct=False)
        hover_packets = self._logs.take_new_ranges_packets()
        try:
            x, y = self._wall_position.take_reference(hover_packets)
        except ValueError as error:
            raise DroneMustLand(f"no reference position: {error}") from error
        with self._lock:
            self._hold_point = HoldPoint(Position(x, y, self._flight_height), time.monotonic())
            self._wall_hold = WallHold(self._wall_position, self._trim)
        self._reference_taken.set()

    def _hover_until_landing_requested(self) -> None:
        while not self._landing_requested.is_set():
            self._check_for_landing()
            self._send(self._target_height(), correct=True)

    def _descend(self) -> None:
        start_height = self._target_height()
        descent_seconds = max(CLIMB_SECONDS_PER_METRE * start_height, SETPOINT_PERIOD_SECONDS)
        start = time.monotonic()
        while (elapsed := time.monotonic() - start) < LANDING_TIMEOUT_SECONDS:
            if self._has_landed():
                return
            height = start_height * (1 - elapsed / descent_seconds)
            self._send(max(height, LANDING_HEIGHT_METRES), correct=True)

    def _send(self, height: float, correct: bool) -> None:
        now = time.monotonic()
        flight_state, received_at = self._logs.flight_state()
        check_for_motor_cut(flight_state, now - received_at, self._flight_height)
        correction = self._correction(now, flight_state) if correct else Correction(0.0, 0.0)
        self._crazyflie.commander.send_zdistance_setpoint(
            self._trim.roll + correction.roll,
            self._trim.pitch + correction.pitch,
            NO_YAW_RATE,
            height,
        )
        time.sleep(SETPOINT_PERIOD_SECONDS)

    def _correction(self, now: float, flight_state: dict[str, float]) -> Correction:
        new_ranges_packets = self._logs.take_new_ranges_packets()
        with self._lock:
            if self._wall_hold is None or self._hold_point is None:
                return Correction(0.0, 0.0)
            targets = self._hold_point.targets_at(now)
            return self._wall_hold.correction(now, flight_state, new_ranges_packets, targets)

    def _check_for_landing(self) -> None:
        flight_state, _ = self._logs.flight_state()
        packet = self._logs.latest_ranges_packet()
        walls = {
            side: None if packet is None else wall_distance(packet, side) for side in (*SIDES, "up")
        }
        with self._lock:
            assert self._wall_hold is not None and self._hold_point is not None
            targets = self._hold_point.targets_at(time.monotonic())
            distance_from_hold_point = self._wall_hold.distance_from(targets)
        check_for_landing(walls, flight_state["pm.vbat"], distance_from_hold_point)

    def _target_height(self) -> float:
        with self._lock:
            if self._hold_point is None:
                return self._flight_height
            return self._hold_point.targets_at(time.monotonic()).height

    def _has_landed(self) -> bool:
        flight_state, _ = self._logs.flight_state()
        return (
            flight_state["range.zrange"] <= LANDED_Z_RANGER_MILLIMETRES
            and flight_state["stateEstimate.z"] <= LANDED_HEIGHT_METRES
        )

    def _cut_motors(self) -> None:
        self._crazyflie.commander.send_stop_setpoint()
        self._crazyflie.commander.send_notify_setpoint_stop()
        self._crazyflie.supervisor.send_arming_request(False)
