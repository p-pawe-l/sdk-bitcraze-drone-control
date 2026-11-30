from dataclasses import dataclass

from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.data_model.Rotation import Rotation


@dataclass
class SensorReadings:
    timestamp: float
    position: Position
    battery_v: float
    ranges: dict[str, float]
    rotation: Rotation
