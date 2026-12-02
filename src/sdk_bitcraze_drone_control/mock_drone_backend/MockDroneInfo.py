from dataclasses import dataclass

from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo
from sdk_bitcraze_drone_control.data_model.Position import Position


@dataclass
class MockDroneInfo(DroneInfo):
    drone_id: str
    start: Position

    @property
    def id(self) -> str:
        return self.drone_id

    @property
    def name(self) -> str:
        return self.drone_id
