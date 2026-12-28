from typing import Protocol

from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.backend.Scanner import Scanner
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo


class DroneFactory(Protocol):
    def create_scanner(self) -> Scanner: ...

    def connect(self, info: DroneInfo, timeout: float) -> DroneController:
        """Connect to a drone and pick the controller that can fly it.

        Args:
            info: Drone found by the scanner.
            timeout: Seconds to wait for the drone's first data.

        Returns:
            A connected controller; the caller disconnects it.

        Raises:
            TypeError: If the info comes from another backend.
            TimeoutError: If the drone sends no data in time.
        """
        ...
