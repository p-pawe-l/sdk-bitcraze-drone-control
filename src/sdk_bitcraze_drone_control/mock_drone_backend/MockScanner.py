from sdk_bitcraze_drone_control.backend.Scanner import Scanner
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo
from sdk_bitcraze_drone_control.mock_drone_backend.MockDroneInfo import MockDroneInfo


class MockScanner(Scanner):
    def __init__(self, drones: list[MockDroneInfo]):
        self._drones = drones  # list shared with MockDroneFactory

    def scan(self) -> list[DroneInfo]:
        return list(self._drones)
