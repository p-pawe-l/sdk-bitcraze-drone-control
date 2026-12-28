from typing import NamedTuple

GROUND_TILT_TO_TRIM_DEGREES = (0.4, 1.1)
MAX_GROUND_TILT_DEGREES = 3.0


class Trim(NamedTuple):
    roll: float
    pitch: float


def trim_from_ground_tilt(ground_roll: float, ground_pitch: float) -> Trim:
    steepest_tilt = max(abs(ground_roll), abs(ground_pitch))
    if steepest_tilt > MAX_GROUND_TILT_DEGREES:
        raise ValueError(
            f"the drone stands crooked: roll {ground_roll:+.1f}, pitch {ground_pitch:+.1f}"
            " degrees, put it down flat"
        )
    roll_offset, pitch_offset = GROUND_TILT_TO_TRIM_DEGREES
    return Trim(ground_roll + roll_offset, ground_pitch + pitch_offset)
