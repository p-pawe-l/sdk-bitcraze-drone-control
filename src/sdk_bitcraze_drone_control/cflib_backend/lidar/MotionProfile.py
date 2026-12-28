import math
from typing import NamedTuple

TOP_SPEED_METRES_PER_SECOND = 0.15
ACCELERATION_METRES_PER_SECOND_SQUARED = 0.1


class MotionAlongLine(NamedTuple):
    distance: float
    speed: float
    acceleration: float


class MotionProfile:
    def __init__(
        self,
        distance: float,
        top_speed: float = TOP_SPEED_METRES_PER_SECOND,
        acceleration: float = ACCELERATION_METRES_PER_SECOND_SQUARED,
    ) -> None:
        peak_speed_of_short_trip = math.sqrt(acceleration * distance)
        self._distance = distance
        self._acceleration = acceleration
        self._peak_speed = min(top_speed, peak_speed_of_short_trip)
        self._speeding_up_seconds = self._peak_speed / acceleration
        self._speeding_up_distance = self._peak_speed * self._speeding_up_seconds / 2
        cruising_distance = distance - 2 * self._speeding_up_distance
        self._cruising_seconds = cruising_distance / self._peak_speed if distance > 0 else 0.0
        self.total_seconds = 2 * self._speeding_up_seconds + self._cruising_seconds

    def at(self, seconds: float) -> MotionAlongLine:
        braking_start = self._speeding_up_seconds + self._cruising_seconds
        seconds_until_stop = self.total_seconds - seconds
        if self._distance <= 0 or seconds <= 0:
            return MotionAlongLine(0.0, 0.0, 0.0)
        if seconds < self._speeding_up_seconds:
            distance = self._acceleration * seconds**2 / 2
            return MotionAlongLine(distance, self._acceleration * seconds, self._acceleration)
        if seconds < braking_start:
            cruised = self._peak_speed * (seconds - self._speeding_up_seconds)
            return MotionAlongLine(self._speeding_up_distance + cruised, self._peak_speed, 0.0)
        if seconds_until_stop > 0:
            distance_left = self._acceleration * seconds_until_stop**2 / 2
            speed = self._acceleration * seconds_until_stop
            return MotionAlongLine(self._distance - distance_left, speed, -self._acceleration)
        return MotionAlongLine(self._distance, 0.0, 0.0)
