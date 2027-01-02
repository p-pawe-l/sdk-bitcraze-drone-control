from typing import Self

from sdk_bitcraze_drone_control.backend.DroneFactory import DroneFactory
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo
from sdk_bitcraze_drone_control.flight_logging.FlightLogger import FlightLogger
from sdk_bitcraze_drone_control.user_api.Drone import Drone
from sdk_bitcraze_drone_control.user_api.Swarm import Swarm

DEFAULT_CONNECT_TIMEOUT = 5.0  # s


class SwarmSDK:
    def __init__(self, factory: DroneFactory, logger: FlightLogger | None = None):
        self._factory = factory
        self._logger = logger
        self._drones: list[Drone] = []

    def scan(self) -> list[DroneInfo]:
        """Returns the drones that can be reached right now."""
        return self._factory.create_scanner().scan()

    def connect(self, info: DroneInfo, timeout: float = DEFAULT_CONNECT_TIMEOUT) -> Drone:
        if any(drone.id == info.id for drone in self._drones):
            raise ValueError(f"Drone {info.id!r} is already connected")
        controller = self._factory.create_controller(info)
        try:
            controller.connect(timeout)
        except Exception as error:
            if self._logger is not None:
                self._logger.log(info.id, "error", {"command": "connect", "message": str(error)})
            raise
        drone = Drone(info, controller, self._logger)
        self._drones.append(drone)
        return drone

    def connect_swarm(
        self, infos: list[DroneInfo], timeout: float = DEFAULT_CONNECT_TIMEOUT
    ) -> Swarm:
        if len(infos) < 2:
            raise ValueError("A swarm requires at least 2 drones")
        return Swarm([self.connect(info, timeout) for info in infos])

    def disconnect(self, drone: Drone) -> None:
        """Land the drone if needed, disconnect it and allow connecting it again.

        A Swarm containing the drone is not updated; create a new one without it.

        Args:
            drone: A drone connected with this SDK.

        Returns:
            None.

        Raises:
            ValueError: If the drone is not connected with this SDK.
            Exception: Any error from the drone's last command, landing or disconnecting.
                The drone is released anyway.
        """
        if drone not in self._drones:
            raise ValueError(f"Drone {drone.id!r} is not connected")
        try:
            drone.disconnect()
        finally:
            self._drones.remove(drone)

    def disconnect_by_id(self, drone_id: str) -> None:
        for drone in self._drones:
            if drone.id == drone_id:
                self.disconnect(drone)
                return
        raise ValueError(f"Drone {drone_id!r} is not connected")

    def close(self) -> None:
        """Disconnects every drone (landing it first if needed) and closes the logger."""
        errors: list[Exception] = []
        for drone in self._drones:
            try:
                drone.disconnect()
            except Exception as error:  # keep going, the other drones must still land
                errors.append(error)
        self._drones.clear()
        if self._logger is not None:
            self._logger.close()
        if errors:
            raise errors[0]

    # with SwarmSDK(...) as sdk
    def __enter__(self) -> Self:
        return self

    def __exit__(self, *exc) -> None:
        self.close()
