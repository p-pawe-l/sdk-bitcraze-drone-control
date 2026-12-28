import math
from typing import NamedTuple

from sdk_bitcraze_drone_control.cflib_backend.lidar.AxisObserver import AxisObserver
from sdk_bitcraze_drone_control.cflib_backend.lidar.GroundTrim import Trim
from sdk_bitcraze_drone_control.cflib_backend.lidar.HoldPoint import HoldPointTargets
from sdk_bitcraze_drone_control.cflib_backend.lidar.WallPosition import (
    AxisReading,
    RangesPacket,
    WallPosition,
)
from sdk_bitcraze_drone_control.cflib_backend.lidar.WallRegulator import (
    STALE_READING_SECONDS,
    correction_on_axis,
)

MAX_PREDICTION_STEP_SECONDS = 0.1


class Correction(NamedTuple):
    roll: float
    pitch: float


class WallHold:
    def __init__(self, wall_position: WallPosition, trim: Trim) -> None:
        self._wall_position = wall_position
        self._trim = trim
        self._forward = AxisObserver(trim.pitch)
        self._left = AxisObserver(trim.roll)
        self._last_tick: float | None = None
        self._last_measured_positions: tuple[float | None, float | None] = (None, None)
        self._correction = Correction(0.0, 0.0)

    def correction(
        self,
        now: float,
        flight_state: dict[str, float],
        new_ranges_packets: list[RangesPacket],
        targets: HoldPointTargets,
    ) -> Correction:
        step = 0.0 if self._last_tick is None else now - self._last_tick
        step = min(step, MAX_PREDICTION_STEP_SECONDS)
        self._last_tick = now
        self._forward.predict(now, flight_state["stabilizer.pitch"], step)
        self._left.predict(now, flight_state["stabilizer.roll"], step)
        new_reading = self._read_walls(now, new_ranges_packets)
        if new_reading or self._has_stale_axis(now):
            self._correction = Correction(
                roll=correction_on_axis(self._left, targets.left, self._trim.roll, now),
                pitch=correction_on_axis(self._forward, targets.forward, self._trim.pitch, now),
            )
        return self._correction

    def position(self) -> tuple[float | None, float | None]:
        return (
            self._forward.position if self._forward.ready else None,
            self._left.position if self._left.ready else None,
        )

    def distance_from(self, targets: HoldPointTargets) -> float:
        forward_position, left_position = self.position()
        forward_error = (
            0.0 if forward_position is None else forward_position - targets.forward.position
        )
        left_error = 0.0 if left_position is None else left_position - targets.left.position
        return math.hypot(forward_error, left_error)

    def _read_walls(self, now: float, new_ranges_packets: list[RangesPacket]) -> bool:
        if not new_ranges_packets:
            return False
        forward_walls_changed = left_walls_changed = False
        for packet in new_ranges_packets:
            forward_reading, left_reading = self._wall_position.update_position(packet)
            forward_walls_changed |= forward_reading.walls_changed
            left_walls_changed |= left_reading.walls_changed
        measured_positions = (forward_reading.position, left_reading.position)
        if measured_positions == self._last_measured_positions:
            return False
        self._last_measured_positions = measured_positions
        self._correct(
            self._forward, AxisReading(forward_reading.position, forward_walls_changed), now
        )
        self._correct(self._left, AxisReading(left_reading.position, left_walls_changed), now)
        return True

    @staticmethod
    def _correct(observer: AxisObserver, reading: AxisReading, now: float) -> None:
        if reading.position is not None:
            observer.correct(now, reading.position, reading.walls_changed)

    def _has_stale_axis(self, now: float) -> bool:
        return any(
            observer.ready and now - observer.last_reading_time >= STALE_READING_SECONDS
            for observer in (self._forward, self._left)
        )
