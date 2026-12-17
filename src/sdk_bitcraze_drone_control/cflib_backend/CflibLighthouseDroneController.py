import threading

from cflib.positioning.position_hl_commander import PositionHlCommander

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneController import CflibDroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.data_model.Position import Position

STOP_DURATION_S = 1.0


class CflibLighthouseDroneController(CflibDroneController):
    """Fly to absolute positions in the Lighthouse coordinate frame."""

    def __init__(self, info: CflibDroneInfo) -> None:
        """Create a disconnected Lighthouse controller.

        Args:
            info: Radio address and deck information for the drone.

        Returns:
            None.

        Raises:
            None.
        """
        super().__init__(info)
        self._flight_commander: PositionHlCommander | None = None
        self._stopped = threading.Event()

    def connect(self, timeout: float) -> None:
        """Connect and configure Lighthouse positioning, closing the link if setup fails.

        Args:
            timeout: Seconds to wait for the first telemetry packet.

        Returns:
            None.

        Raises:
            TimeoutError: If no telemetry arrives before the deadline.
            KeyError: If the firmware lacks the Lighthouse method parameter.
            AttributeError: If the firmware marks the parameter as read-only.
        """
        self._first_packet.clear()
        super().connect(timeout)
        try:
            self._cf.param.set_value("lighthouse.method", 0)
        except BaseException:
            self.disconnect()
            raise

    def disconnect(self) -> None:
        """Release the commander before closing the radio link.

        Args:
            None.

        Returns:
            None.

        Raises:
            None.
        """
        self._flight_commander = None
        super().disconnect()

    def _require_commander(self) -> PositionHlCommander:
        """Return the commander for the current flight.

        Args:
            None.

        Returns:
            The active position commander.

        Raises:
            RuntimeError: If no flight is active.
        """
        if self._flight_commander is None:
            raise RuntimeError(f"{self._info.id}: not flying, take off first")
        return self._flight_commander

    def takeoff(self, height: float) -> None:
        """Start a flight from the latest measured position.

        Args:
            height: Target altitude in meters in the Lighthouse frame.

        Returns:
            None.

        Raises:
            ConnectionError: If the drone is disconnected.
            RuntimeError: If already flying or telemetry is unavailable.
        """
        if not self.is_connected():
            raise ConnectionError(f"{self._info.id}: not connected")
        if self._flight_commander is not None:
            raise RuntimeError(f"{self._info.id}: already flying")

        start = self.get_position()
        commander = PositionHlCommander(self._cf, x=start.x, y=start.y, z=start.z)
        self._flight_commander = commander
        commander.take_off(height)

    def goto(self, position: Position) -> None:
        """Fly to a waypoint and wait for the planned travel time.

        Args:
            position: Absolute Lighthouse coordinates in meters.

        Returns:
            None.

        Raises:
            RuntimeError: If no flight is active or telemetry is missing after a stop.
        """
        commander = self._require_commander()
        self._stopped.clear()
        commander.go_to(position.x, position.y, position.z)
        if self._stopped.is_set():
            # cflib caches the original target after its blocking wait, even on interruption.
            # It has no public setter for the starting point of the next trajectory.
            actual = self.get_position()
            commander._x, commander._y, commander._z = actual.x, actual.y, actual.z

    def rotate(self, yaw: float) -> None:
        """Reject rotation because PositionHlCommander does not expose yaw control.

        Args:
            yaw: Requested yaw in degrees.

        Returns:
            None.

        Raises:
            NotImplementedError: Always.
        """
        raise NotImplementedError("Lighthouse rotation is not supported by PositionHlCommander")

    def land(self) -> None:
        """Land and release the commander after touchdown.

        Args:
            None.

        Returns:
            None.

        Raises:
            RuntimeError: If no flight is active.
        """
        self._require_commander().land()
        self._flight_commander = None

    def stop(self) -> None:
        """Override the current trajectory with a hold at the measured position.

        Args:
            None.

        Returns:
            None.

        Raises:
            RuntimeError: If no flight is active or telemetry is unavailable.
        """
        self._require_commander()
        current = self.get_position()
        self._cf.high_level_commander.go_to(
            current.x, current.y, current.z, yaw=0.0, duration_s=STOP_DURATION_S, relative=False
        )
        self._stopped.set()
