from typing import Protocol

from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.backend.Scanner import Scanner
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo


class DroneFactory(Protocol):
    def create_scanner(self) -> Scanner: ...

    def create_controller(self, info: DroneInfo) -> DroneController: ...
