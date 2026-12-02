from typing import Self

from sdk_bitcraze_drone_control.backend.DroneFactory import DroneFactory
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo
from sdk_bitcraze_drone_control.flight_logging.FlightLogger import FlightLogger
from sdk_bitcraze_drone_control.user_api.Drone import Drone
from sdk_bitcraze_drone_control.user_api.Swarm import Swarm


class SwarmSDK:
    def __init__(self, factory: DroneFactory, logger: FlightLogger | None = None):
        self._factory = factory
        self._logger = logger
        self._drones: list[Drone] = []

    def scan(self) -> list[DroneInfo]: ...

    def connect(self, info: DroneInfo) -> Drone: ...

    def connect_swarm(self, infos: list[DroneInfo]) -> Swarm: ...

    def close(self) -> None: ...

    # with SwarmSDK(...) as sdk
    def __enter__(self) -> Self:
        return self

    def __exit__(self, *exc) -> None:
        self.close()
