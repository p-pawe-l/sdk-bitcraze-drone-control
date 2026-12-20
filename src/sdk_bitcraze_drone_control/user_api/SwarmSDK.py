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
        """Open swarm links sequentially and roll back this group if connection fails.

        Args:
            infos: At least two distinct drones not already connected to this SDK.
            timeout: Telemetry timeout in seconds per drone.

        Returns:
            The connected swarm in the requested order.

        Raises:
            ValueError: If the group is too small or an ID is already in use.
            TimeoutError: If a drone does not supply telemetry in time.
            ConnectionError: If the backend cannot establish a link.
        """
        if len(infos) < 2:
            raise ValueError("A swarm requires at least 2 drones")
        ids = {drone.id for drone in self._drones}
        for info in infos:
            if info.id in ids:
                raise ValueError(f"Duplicate or already connected drone: {info.id}")
            ids.add(info.id)

        connected: list[Drone] = []
        try:
            for info in infos:
                connected.append(self.connect(info.for_swarm(), timeout))
            return Swarm(connected)
        except BaseException as error:
            for drone in reversed(connected):
                try:
                    drone.disconnect()
                except Exception as cleanup_error:
                    error.add_note(f"{drone.id}: disconnect failed: {cleanup_error}")
                else:
                    self._drones.remove(drone)
            raise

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
