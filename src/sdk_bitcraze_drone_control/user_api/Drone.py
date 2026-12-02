from collections.abc import Callable

from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo
from sdk_bitcraze_drone_control.data_model.DroneState import DroneState
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings
from sdk_bitcraze_drone_control.flight_logging.FlightLogger import FlightLogger


class Drone:
    def __init__(self, info: DroneInfo, controller: DroneController, logger: FlightLogger | None):
        self.id = info.id
        self.info = info
        self._ctrl = controller
        self._logger = logger
        self._path: list[Position] = []

    def prepare(self) -> bool: ...

    def takeoff(self, height: float = 0.5) -> None: ...

    def goto(self, waypoint: Position) -> None: ...

    def rotate(self, yaw: float) -> None: ...

    def follow(self, path: list[Position]) -> None: ...

    def update_path(self, path: list[Position]) -> None: ...

    def is_moving(self) -> bool: ...

    def wait(self) -> None: ...

    def land(self) -> None: ...

    def stop(self) -> None: ...

    def state(self) -> DroneState: ...

    def on_reading(self, callback: Callable[[SensorReadings], None]) -> None: ...

    def disconnect(self) -> None:
        self._ctrl.disconnect()
