from collections.abc import Collection

from sdk_bitcraze_drone_control.data_model.DroneState import DroneState
from sdk_bitcraze_drone_control.data_model.FlightState import FlightState
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.user_api.Drone import Drone


class Swarm:
    """A group of drones driven by one command.

    Commands are sent to every drone without waiting, so the drones carry them
    out at the same time; call wait() to block until all of them are done.

    The group is fixed: a drone released with SwarmSDK.disconnect() stays in it.
    Create a new Swarm from the remaining drones before sending further commands.
    """

    def __init__(self, drones: list[Drone]):
        if len(drones) < 2:
            raise ValueError("A swarm requires at least 2 drones")
        self._drones = drones

    def drones(self) -> list[Drone]:
        return self._drones

    def prepare(self) -> dict[str, bool]:
        return {drone.id: drone.prepare() for drone in self._drones}

    def takeoff(self, height: float) -> None:
        # All or nothing: no drone leaves the ground unless every one is ready (NF4).
        not_ready = [
            drone.id
            for drone in self._drones
            if drone.state().flight not in (FlightState.READY, FlightState.LANDED)
        ]
        if not_ready:
            raise RuntimeError(f"Takeoff refused, not ready: {', '.join(not_ready)}")
        for drone in self._drones:
            drone.takeoff(height)

    def goto(self, targets: dict[str, Position]) -> None:
        for drone in self._selected(targets):
            drone.goto(targets[drone.id])

    def rotate(self, targets: dict[str, float]) -> None:
        for drone in self._selected(targets):
            drone.rotate(targets[drone.id])

    def follow(self, paths: dict[str, list[Position]]) -> None:
        for drone in self._selected(paths):
            drone.follow(paths[drone.id])

    def wait(self) -> None:
        """Waits for every drone, then raises the first error, if any."""
        errors: list[Exception] = []
        for drone in self._drones:
            try:
                drone.wait()
            except Exception as error:
                errors.append(error)
        if errors:
            raise errors[0]

    def land(self) -> None:
        for drone in self._drones:
            drone.land()

    def stop(self) -> None:
        for drone in self._drones:
            drone.stop()

    def states(self) -> dict[str, DroneState]:
        return {drone.id: drone.state() for drone in self._drones}

    def _selected(self, ids: Collection[str]) -> list[Drone]:
        unknown = set(ids) - {drone.id for drone in self._drones}
        if unknown:
            raise KeyError(f"Not in this swarm: {', '.join(sorted(unknown))}")
        return [drone for drone in self._drones if drone.id in ids]
