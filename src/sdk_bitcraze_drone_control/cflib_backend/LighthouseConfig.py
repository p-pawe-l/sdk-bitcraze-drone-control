import math
from dataclasses import dataclass, fields


@dataclass(frozen=True)
class LighthouseConfig:
    """How CflibLighthouseDroneController flies: speeds and command timing."""

    flight_speed_m_s: float = 0.3  # average over a move; the peak is about twice as high
    yaw_rate_deg_s: float = 45.0  # average over a turn
    min_duration_s: float = 1.0  # shortest takeoff, move, turn or landing
    stop_duration_s: float = 1.0  # time to settle into the hold after stop()
    landing_margin_s: float = 0.5  # extra wait after the descent before the motors stop

    def __post_init__(self) -> None:
        """Reject values that would give a trajectory no usable duration.

        Args:
            None.

        Returns:
            None.

        Raises:
            ValueError: If a value is not finite and positive.
        """
        for field in fields(self):
            value = getattr(self, field.name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{field.name} must be finite and positive, got {value}")
