from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.backend.DroneFactory import DroneFactory
from sdk_bitcraze_drone_control.backend.Scanner import Scanner
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.mock_drone_backend.MockDroneController import MockDroneController
from sdk_bitcraze_drone_control.mock_drone_backend.MockDroneInfo import MockDroneInfo
from sdk_bitcraze_drone_control.mock_drone_backend.MockScanner import MockScanner


class MockDroneFactory(DroneFactory):
    def __init__(self):
        self._drones: list[MockDroneInfo] = []

    def create_scanner(self) -> Scanner:
        return MockScanner(self._drones)

    def create_controller(self, info: DroneInfo) -> DroneController:
        if not isinstance(info, MockDroneInfo):
            raise TypeError("MockDroneFactory requires MockDroneInfo")
        return MockDroneController(info)

    def add_drone(self, id: str, start: Position) -> MockDroneInfo: ...
