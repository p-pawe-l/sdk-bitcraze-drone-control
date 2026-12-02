from dataclasses import dataclass

from sdk_bitcraze_drone_control.data_model.Position import Position


@dataclass
class SensorReadings:
    timestamp: float
    position: Position
    yaw: float
    battery_v: float
    ranges: dict[str, float]
