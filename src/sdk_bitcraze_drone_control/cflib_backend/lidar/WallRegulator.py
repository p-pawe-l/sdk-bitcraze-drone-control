import math
from typing import NamedTuple

from sdk_bitcraze_drone_control.cflib_backend.lidar.AxisObserver import GRAVITY, AxisObserver

POSITION_GAIN_DEGREES_PER_METRE = 6.0
SPEED_GAIN_DEGREES_PER_METRE_PER_SECOND = 14.0
MAX_CORRECTION_DEGREES = 3.0
STALE_READING_SECONDS = 0.5


class AxisTarget(NamedTuple):
    position: float
    speed: float = 0.0
    acceleration: float = 0.0


def tilt_for_acceleration(acceleration: float) -> float:
    return -math.degrees(acceleration / GRAVITY)


def correction_on_axis(
    observer: AxisObserver, target: AxisTarget, trim_degrees: float, now: float
) -> float:
    if not observer.ready:
        return 0.0
    correction = observer.pull_tilt_degrees() - trim_degrees
    correction += tilt_for_acceleration(target.acceleration)
    if now - observer.last_reading_time < STALE_READING_SECONDS:
        correction += POSITION_GAIN_DEGREES_PER_METRE * (observer.position - target.position)
        correction += SPEED_GAIN_DEGREES_PER_METRE_PER_SECOND * (observer.speed - target.speed)
    return max(-MAX_CORRECTION_DEGREES, min(MAX_CORRECTION_DEGREES, correction))
