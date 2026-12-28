import math
import threading
from collections.abc import Mapping

from cflib.crazyflie.high_level_commander import HighLevelCommander

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneController import CflibDroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.FlightCommandWait import FlightCommandWait
from sdk_bitcraze_drone_control.data_model.Position import Position

FLIGHT_SPEED_M_S = 0.5
YAW_RATE_DEG_S = 45.0
MIN_DURATION_S = 1.0
STOP_DURATION_S = 1.0
LANDING_MARGIN_S = 0.5

LIGHTHOUSE_CROSSING_BEAMS_METHOD: int = 0
DEFAULT_FIRMWARE_VALUES: Mapping[str, float] = {
    "lighthouse.method": LIGHTHOUSE_CROSSING_BEAMS_METHOD
}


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
        self._target_yaw_deg: float | None = None  # None while grounded
        self._initialized = False  # True once lazy_init() ran on this connection
        self._command_wait = FlightCommandWait(info.id)
        self._command_lock = threading.Lock()

    def connect(self, timeout: float) -> None:
        """Open the link and wait for telemetry, leaving the firmware settings untouched.

        Args:
            timeout: Seconds to wait for the first telemetry packet.

        Returns:
            None.

        Raises:
            TimeoutError: If no telemetry arrives before the deadline.
        """
        self._first_packet.clear()
        self._initialized = False  # the drone may have rebooted since the last link
        super().connect(timeout)

    def prepare(self) -> bool:
        """Arm the motors, running lazy_init() first if nobody has called it yet.

        Args:
            None.

        Returns:
            True when the drone is armed, False if it is disconnected.

        Raises:
            KeyError: If the firmware lacks one of the default parameters.
            AttributeError: If the firmware marks one of them as read-only.
        """
        if not self.is_connected():
            return False
        if not self._initialized:
            self.lazy_init()
        return super().prepare()

    def lazy_init(self, values: Mapping[str, float] = DEFAULT_FIRMWARE_VALUES) -> None:
        """Set firmware parameters on the connected drone.

        Call it between connect() and prepare() to use other values; prepare() then
        leaves them alone. The given values replace the defaults, they are not merged.

        Args:
            values: Firmware values by full parameter name, such as "lighthouse.method".

        Returns:
            None.

        Raises:
            ConnectionError: If the drone is disconnected.
            KeyError: If the firmware lacks one of the parameters.
            AttributeError: If the firmware marks one of them as read-only.
        """
        for key, value in values.items():
            self._cf.param.set_value(key, value)
        self._initialized = True

    def disconnect(self) -> None:
        """Clear the flight target before closing the radio link.

        Args:
            None.

        Returns:
            None.

        Raises:
            None.
        """
        self._target_yaw_deg = None
        super().disconnect()

    @property
    def _commander(self) -> HighLevelCommander:
        """Get the firmware trajectory interface for the current link.

        Args:
            None.

        Returns:
            The connected drone's high-level commander.

        Raises:
            ConnectionError: If the drone is disconnected.
        """
        return self._cf.high_level_commander

    def takeoff(self, height: float) -> None:
        """Start a flight from the latest measured position.

        Args:
            height: Target altitude in meters in the Lighthouse frame.

        Returns:
            None.

        Raises:
            ConnectionError: If the drone is disconnected.
            RuntimeError: If already flying or telemetry is unavailable.
            ValueError: If the target height is not finite and positive.
        """
        if not self.is_connected():
            raise ConnectionError(f"{self._info.id}: not connected")
        if self._target_yaw_deg is not None:
            raise RuntimeError(f"{self._info.id}: already flying")
        if not math.isfinite(height) or height <= 0:
            raise ValueError("Takeoff height must be finite and positive")

        with self._command_lock:
            self._command_wait.begin_command()
            start = self.get_readings()
            duration_s = max(MIN_DURATION_S, abs(height - start.position.z) / FLIGHT_SPEED_M_S)
            self._commander.takeoff(height, duration_s, yaw=None)
            self._target_yaw_deg = start.yaw
        self._command_wait.wait(duration_s)

    def _require_flight(self) -> float:
        """Check that the drone has an active flight target.

        Args:
            None.

        Returns:
            The commanded heading in degrees.

        Raises:
            RuntimeError: If no flight is active.
        """
        if self._target_yaw_deg is None:
            raise RuntimeError(f"{self._info.id}: not flying, take off first")
        return self._target_yaw_deg

    def goto(self, position: Position) -> None:
        """Fly to a waypoint while preserving the commanded heading.

        Args:
            position: Absolute Lighthouse coordinates in meters.

        Returns:
            None.

        Raises:
            RuntimeError: If no flight is active or telemetry is unavailable.
        """
        with self._command_lock:
            yaw_deg = self._require_flight()
            self._command_wait.begin_command()
            distance_m = self.get_position().distance_to(position)
            duration_s = max(MIN_DURATION_S, distance_m / FLIGHT_SPEED_M_S)
            self._move(position, yaw_deg, duration_s)
        self._command_wait.wait(duration_s)

    def rotate(self, yaw: float) -> None:
        """Turn in place to an absolute heading in the Lighthouse frame.

        Args:
            yaw: Target heading in degrees.

        Returns:
            None.

        Raises:
            RuntimeError: If no flight is active or telemetry is unavailable.
            ValueError: If yaw is not finite.
        """
        if not math.isfinite(yaw):
            raise ValueError("Yaw must be finite")
        with self._command_lock:
            self._require_flight()
            self._command_wait.begin_command()
            current = self.get_readings()
            turn_deg = math.remainder(yaw - current.yaw, 360.0)
            duration_s = max(MIN_DURATION_S, abs(turn_deg) / YAW_RATE_DEG_S)
            self._move(current.position, math.remainder(yaw, 360.0), duration_s)
        self._command_wait.wait(duration_s)

    def _move(self, position: Position, yaw_deg: float, duration_s: float) -> None:
        """Send an absolute trajectory while the caller holds the command lock.

        Args:
            position: Lighthouse target in meters.
            yaw_deg: Absolute heading in degrees.
            duration_s: Planned travel time in seconds.

        Returns:
            None.

        Raises:
            ConnectionError: If the link is unavailable.
        """
        self._commander.go_to(
            position.x, position.y, position.z, yaw=math.radians(yaw_deg), duration_s=duration_s
        )
        self._target_yaw_deg = yaw_deg

    def land(self) -> None:
        """Descend to the Lighthouse floor and stop the motors after the landing margin.

        Args:
            None.

        Returns:
            None.

        Raises:
            RuntimeError: If no flight is active or telemetry is unavailable.
        """
        # A concurrent stop must never shorten the descent and cut the motors early.
        with self._command_lock:
            self._require_flight()
            self._command_wait.begin_landing()
            duration_s = max(MIN_DURATION_S, self.get_position().z / FLIGHT_SPEED_M_S)
            self._commander.land(0.0, duration_s, yaw=None)
            self._command_wait.wait(duration_s + LANDING_MARGIN_S)
            self._commander.stop()
            self._target_yaw_deg = None

    def stop(self) -> None:
        """Override the current trajectory with a hold at the measured position.

        Args:
            None.

        Returns:
            None.

        Raises:
            RuntimeError: If no flight is active or telemetry is unavailable.
        """
        with self._command_lock:
            self._require_flight()
            current = self.get_readings()
            self._move(current.position, current.yaw, STOP_DURATION_S)
            self._command_wait.interrupt()
