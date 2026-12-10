import threading
from collections.abc import Callable

from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo
from sdk_bitcraze_drone_control.data_model.DroneState import DroneState
from sdk_bitcraze_drone_control.data_model.FlightState import FlightState
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings
from sdk_bitcraze_drone_control.flight_logging.FlightLogger import FlightLogger


class Drone:
    """A connected drone.

    Flight commands (takeoff, goto, rotate, land) return at once and run in a
    background thread, so several drones can fly at the same time. A new command
    waits for the previous one to finish; wait() blocks until the drone is idle
    and re-raises an error from the last command.
    """

    def __init__(self, info: DroneInfo, controller: DroneController, logger: FlightLogger | None):
        self.id = info.id
        self.info = info
        self._ctrl = controller
        self._logger = logger
        self._path: list[Position] = []  # waypoints still to visit in follow()
        self._path_lock = threading.Lock()  # the path is read by the flight thread
        self._flight = FlightState.IDLE
        self._worker: threading.Thread | None = None
        self._command: str | None = None  # name of the command the worker runs
        self._error: Exception | None = None
        self._log("connected", name=info.name)

    def prepare(self) -> bool:
        """Runs the preflight check; takeoff is refused until it passes."""
        self.wait()
        ready = self._ctrl.prepare()
        if ready:
            self._flight = FlightState.READY
        self._log("prepare", ready=ready)
        return ready

    def takeoff(self, height: float = 0.5) -> None:
        self.wait()
        if self._flight not in (FlightState.READY, FlightState.LANDED):
            self._log("refused", command="takeoff", flight=self._flight.name)
            raise RuntimeError(f"{self.id}: takeoff refused, run prepare() first")
        self._log("takeoff", height=height)
        self._flight = FlightState.FLYING
        self._run("takeoff", self._ctrl.takeoff, height)

    def goto(self, waypoint: Position) -> None:
        self._require_flying("goto")
        self._log("goto", target=waypoint)
        self._run("goto", self._ctrl.goto, waypoint)

    def rotate(self, yaw: float) -> None:
        self._require_flying("rotate")
        self._log("rotate", yaw=yaw)
        self._run("rotate", self._ctrl.rotate, yaw)

    def follow(self, path: list[Position]) -> None:
        """Flies through the waypoints in order."""
        self._require_flying("follow")
        with self._path_lock:
            self._path = list(path)
        self._log("follow", waypoints=len(path))
        self._run("follow", self._follow_path)

    def update_path(self, path: list[Position]) -> None:
        """Replaces the remaining waypoints while the drone follows a path.

        The drone finishes the leg it is on, then continues with the new path.
        Refused unless follow() is running, since nothing would fly the new path.
        """
        if self._flight is not FlightState.FLYING or not self._is_following():
            self._log("refused", command="update_path", flight=self._flight.name)
            raise RuntimeError(f"{self.id}: cannot update path, drone is not following one")
        with self._path_lock:
            self._path = list(path)
        self._log("update_path", waypoints=len(path))

    def is_moving(self) -> bool:
        return self._worker is not None and self._worker.is_alive()

    def wait(self) -> None:
        """Blocks until the current command is done; raises its error, if any."""
        if self._worker is not None:
            self._worker.join()
        if self._error is not None:
            error, self._error = self._error, None
            raise error

    def land(self) -> None:
        self.wait()
        self._log("land")
        self._run("land", self._land)

    def stop(self) -> None:
        """Interrupts the current command at once; the drone hovers in place."""
        self._log("stop")
        with self._path_lock:
            self._path.clear()  # otherwise follow() would carry on with the next waypoint
        self._ctrl.stop()
        if self._worker is not None:
            self._worker.join()

    def state(self) -> DroneState:
        return DroneState(
            info=self.info,
            connected=self._ctrl.is_connected(),
            flight=self._flight,
            readings=self._ctrl.get_readings(),
        )

    def on_reading(self, callback: Callable[[SensorReadings], None]) -> None: ...

    def disconnect(self) -> None:
        """Lands the drone first if it may still be in the air."""
        try:
            self.wait()
        finally:
            try:
                if self._flight in (FlightState.FLYING, FlightState.ERROR):
                    self.land()
                    self.wait()
            finally:
                self._ctrl.disconnect()
                self._log("disconnected")

    def _is_following(self) -> bool:
        return self.is_moving() and self._command == "follow"

    def _follow_path(self) -> None:
        while (waypoint := self._next_waypoint()) is not None:
            self._ctrl.goto(waypoint)

    def _next_waypoint(self) -> Position | None:
        with self._path_lock:
            return self._path.pop(0) if self._path else None

    def _land(self) -> None:
        self._ctrl.land()
        self._flight = FlightState.LANDED

    def _require_flying(self, command: str) -> None:
        self.wait()
        if self._flight is not FlightState.FLYING:
            self._log("refused", command=command, flight=self._flight.name)
            raise RuntimeError(f"{self.id}: cannot {command}, drone is not flying")

    def _run(self, command: str, action: Callable[..., None], *args: object) -> None:
        """Runs `action` in a background thread; its error is kept for wait()."""

        def target() -> None:
            try: 
                action(*args)
            except Exception as error:
                self._error = error
                self._flight = FlightState.ERROR
                self._log("error", command=command, message=str(error))
            else:
                self._log("done", command=command, position=self._ctrl.get_position())

        self._command = command
        self._worker = threading.Thread(target=target, name=f"{self.id}-{command}", daemon=True)
        self._worker.start()

    def _log(self, event: str, **data: object) -> None:
        if self._logger is not None:
            self._logger.log(self.id, event, data)
