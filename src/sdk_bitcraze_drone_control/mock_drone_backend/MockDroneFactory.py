from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.backend.DroneFactory import DroneFactory
from sdk_bitcraze_drone_control.backend.Scanner import Scanner
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.mock_drone_backend.MockDroneController import MockDroneController
from sdk_bitcraze_drone_control.mock_drone_backend.MockDroneInfo import MockDroneInfo
from sdk_bitcraze_drone_control.mock_drone_backend.MockScanner import MockScanner


class MockDroneFactory(DroneFactory):
    def __init__(
        self,
        speed: float = 0.5,
        connection_delay_range: tuple[float, float] = (0.2, 1.5),
        disconnect_delay_range: tuple[float, float] = (0.5, 2.0),
    ):
        self._drones: list[MockDroneInfo] = []
        # Applied to every simulated drone; tests make them fast and instant to connect.
        self._speed = speed  # m/s
        self._connection_delay_range = connection_delay_range  # s
        self._disconnect_delay_range = disconnect_delay_range  # s

    def create_scanner(self) -> Scanner:
        return MockScanner(self._drones)

    def connect(self, info: DroneInfo, timeout: float) -> DroneController:
        """Connect to a simulated drone.

        Args:
            info: Drone added with add_drone().
            timeout: Seconds to wait for the simulated link.

        Returns:
            The connected controller.

        Raises:
            TypeError: If the info comes from another backend.
            TimeoutError: If the simulated link is slower than the timeout.
        """
        controller = self.create_controller(info)
        controller.connect(timeout)
        return controller

    def create_controller(self, info: DroneInfo) -> MockDroneController:
        """Create a controller that is not connected yet.

        Args:
            info: Drone added with add_drone().

        Returns:
            The disconnected controller.

        Raises:
            TypeError: If the info comes from another backend.
        """
        if not isinstance(info, MockDroneInfo):
            raise TypeError("MockDroneFactory requires MockDroneInfo")
        return MockDroneController(
            info, self._speed, self._connection_delay_range, self._disconnect_delay_range
        )

    def add_drone(self, id: str, start: Position, battery_v: float = 4.1) -> MockDroneInfo:
        """Places a simulated drone at `start`; it shows up in the next scan."""
        if any(drone.id == id for drone in self._drones):
            raise ValueError(f"Drone {id!r} already exists")
        info = MockDroneInfo(id, start, battery_v)
        self._drones.append(info)
        return info
