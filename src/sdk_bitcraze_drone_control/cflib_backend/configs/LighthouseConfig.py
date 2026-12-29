import math
from dataclasses import dataclass, fields


@dataclass(frozen=True)
class LighthouseConfig:
    """How CflibLighthouseDroneController flies: speeds, command timing and battery limit.
    This values are not yet tested on physical drones. Setting them as defaults requires
    further refinement.
    """

    flight_speed_m_s: float = 0.3
    yaw_rate_deg_s: float = 45.0
    min_duration_s: float = 1.0
    stop_duration_s: float = 1.0
    landing_margin_s: float = 0.5
    min_battery_v: float = 3.6

    def __post_init__(self) -> None:
        """Reject values no flight can use.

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
