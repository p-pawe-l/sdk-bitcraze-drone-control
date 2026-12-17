import time
from collections.abc import Callable, Collection

from sdk_bitcraze_drone_control.data_model.DroneState import DroneState
from sdk_bitcraze_drone_control.data_model.FlightState import FlightState
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.user_api.Drone import Drone

MAX_TELEMETRY_AGE_S = 1.0


class Swarm:
    """A group of drones driven by one command.

    Motion commands check the selected drones before dispatching to their workers.
    Call wait() to collect the results. Radio delivery is not atomic.
    """

    def __init__(self, drones: list[Drone]) -> None:
        """Create a group with stable membership and unique drone IDs.

        Args:
            drones: Connected drones in dispatch order.

        Returns:
            None.

        Raises:
            ValueError: If fewer than two drones are supplied or IDs repeat.
        """
        if len(drones) < 2:
            raise ValueError("A swarm requires at least 2 drones")
        self._drones = {drone.id: drone for drone in drones}
        if len(self._drones) != len(drones):
            raise ValueError("Swarm drone IDs must be unique")

    def drones(self) -> list[Drone]:
        """List the members in dispatch order.

        Args:
            None.

        Returns:
            A copy of the membership list.

        Raises:
            None.
        """
        return list(self._drones.values())

    def prepare(self) -> dict[str, bool]:
        """Prepare each drone sequentially to limit simultaneous radio traffic.

        Args:
            None.

        Returns:
            Readiness by drone ID.

        Raises:
            RuntimeError: If a controller cannot complete preflight.
        """
        return {drone.id: drone.prepare() for drone in self._drones.values()}

    def takeoff(self, height: float) -> None:
        """Start all drones only after every member passes the readiness check.

        Args:
            height: Target altitude in meters.

        Returns:
            None.

        Raises:
            RuntimeError: If a member is not ready or lacks recent telemetry.
        """
        for drone in self._ready(self._drones, (FlightState.READY, FlightState.LANDED)):
            drone.takeoff(height)

    def goto(self, targets: dict[str, Position]) -> None:
        """Dispatch absolute waypoints to selected drones.

        Args:
            targets: Positions in meters by drone ID.

        Returns:
            None.

        Raises:
            KeyError: If a target ID is unknown.
            RuntimeError: If a selected drone is not flying or its link is stale.
        """
        for drone in self._ready(targets):
            drone.goto(targets[drone.id])

    def rotate(self, targets: dict[str, float]) -> None:
        """Dispatch absolute headings to selected drones.

        Args:
            targets: Headings in degrees by drone ID.

        Returns:
            None.

        Raises:
            KeyError: If a target ID is unknown.
            RuntimeError: If a selected drone is not flying or its link is stale.
        """
        for drone in self._ready(targets):
            drone.rotate(targets[drone.id])

    def follow(self, paths: dict[str, list[Position]]) -> None:
        """Start a waypoint sequence on each selected drone.

        Args:
            paths: Ordered positions in meters by drone ID.

        Returns:
            None.

        Raises:
            KeyError: If a path ID is unknown.
            RuntimeError: If a selected drone is not flying or its link is stale.
        """
        for drone in self._ready(paths):
            drone.follow(paths[drone.id])

    def wait(self) -> None:
        """Wait for every worker even if one command fails.

        Args:
            None.

        Returns:
            None.

        Raises:
            Exception: The first worker error, annotated with affected drone IDs.
        """
        self._attempt_all(Drone.wait)

    def land(self) -> None:
        """Request landing on every drone even when a link is stale.

        Args:
            None.

        Returns:
            None.

        Raises:
            Exception: The first dispatch error after all attempts.
        """
        self._attempt_all(Drone.land)

    def stop(self) -> None:
        """Interrupt flight on every drone without requiring fresh telemetry.

        Args:
            None.

        Returns:
            None.

        Raises:
            Exception: The first stop error after all attempts.
        """
        self._attempt_all(Drone.stop)

    def states(self) -> dict[str, DroneState]:
        """Read the latest state of each drone.

        Args:
            None.

        Returns:
            State snapshots by drone ID.

        Raises:
            RuntimeError: If a controller has not received telemetry.
        """
        return {drone.id: drone.state() for drone in self._drones.values()}

    def _ready(
        self, ids: Collection[str], allowed: tuple[FlightState, ...] = (FlightState.FLYING,)
    ) -> list[Drone]:
        """Validate the entire selection after previous commands finish.

        Args:
            ids: Members addressed by the next command.
            allowed: Flight states permitted for this command.

        Returns:
            Validated drones in dispatch order.

        Raises:
            KeyError: If any ID is unknown.
            RuntimeError: If a drone is offline, stale or in the wrong state.
        """
        unknown = set(ids) - self._drones.keys()
        if unknown:
            raise KeyError(f"Not in this swarm: {', '.join(sorted(unknown))}")
        selected = [drone for drone in self._drones.values() if drone.id in ids]
        for drone in selected:
            drone.wait()
        for drone in selected:
            state = drone.state()
            if not state.connected:
                raise RuntimeError(f"{drone.id}: disconnected")
            if state.flight not in allowed:
                raise RuntimeError(f"{drone.id}: not ready ({state.flight.name})")
            age_s = time.time() - state.readings.timestamp
            if not 0 <= age_s <= MAX_TELEMETRY_AGE_S:
                raise RuntimeError(f"{drone.id}: stale telemetry ({age_s:.2f} s)")
        return selected

    def _attempt_all(self, action: Callable[[Drone], None]) -> None:
        """Keep a single link failure from skipping the remaining drones.

        Args:
            action: Operation to attempt on every member.

        Returns:
            None.

        Raises:
            Exception: The first failure with notes identifying all failed drones.
        """
        first_error: Exception | None = None
        for drone in self._drones.values():
            try:
                action(drone)
            except Exception as error:
                if first_error is None:
                    first_error = error
                first_error.add_note(f"{drone.id}: {action.__name__} failed: {error}")
        if first_error is not None:
            raise first_error
