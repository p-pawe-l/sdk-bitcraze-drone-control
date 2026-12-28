import logging
import math
import threading
from collections.abc import Mapping

from cflib.crazyflie.high_level_commander import HighLevelCommander

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneController import CflibDroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.configs.LighthouseConfig import LighthouseConfig
from sdk_bitcraze_drone_control.cflib_backend.exceptions.BatteryLevelError import BatteryLevelError
from sdk_bitcraze_drone_control.cflib_backend.exceptions.NoLighthouseDeckException import (
    NoLighthouseDeckException,
)
from sdk_bitcraze_drone_control.cflib_backend.FlightCommandWait import FlightCommandWait
from sdk_bitcraze_drone_control.data_model.Position import Position

logger = logging.getLogger(__name__)

LIGHTHOUSE_DECK_PARAMETER = "deck.bcLighthouse4"
LIGHTHOUSE_CROSSING_BEAMS_METHOD: int = 0
DEFAULT_FIRMWARE_VALUES: Mapping[str, float] = {
    "lighthouse.method": LIGHTHOUSE_CROSSING_BEAMS_METHOD
}


class CflibLighthouseDroneController(CflibDroneController):
    """Fly to absolute positions in the Lighthouse coordinate frame."""

    def __init__(self, info: CflibDroneInfo, config: LighthouseConfig | None = None) -> None:
        """Create a disconnected Lighthouse controller.

        Args:
            info: Radio address and deck information for the drone.
            config: Speeds, command timing and battery limit; the defaults when omitted.

        Returns:
            None.

        Raises:
            None.
        """
        super().__init__(info)
        self._config = config or LighthouseConfig()
        self._target_yaw_deg: float | None = None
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
        super().connect(timeout)

    def set_config(self, config: LighthouseConfig) -> None:
        """Change the speeds, command timing and battery limit from the next command on.

        Args:
            config: Replaces the whole current config.

        Returns:
            None.

        Raises:
            None.
        """
        self._config = config

    def lazy_init(self, values: Mapping[str, float] = DEFAULT_FIRMWARE_VALUES) -> None:
        """Set firmware parameters on the connected drone.

        Nothing calls this automatically: call it after every connect(), before prepare().
        The given values replace the defaults, they are not merged. Parameters the
        firmware does not have are skipped with a warning.

        Args:
            values: Firmware values by full parameter name, such as "lighthouse.method".

        Returns:
            None.

        Raises:
            ConnectionError: If the drone is disconnected.
            AttributeError: If the firmware marks one of the parameters as read-only.
        """
        for key, value in values.items():
            if not self._has_firmware_parameter(key):
                logger.warning(
                    "%s: dropped parameter = %s: no such firmware parameter", self._info.id, key
                )
                continue
            self._cf.param.set_value(key, value)

    def _has_firmware_parameter(self, name: str) -> bool:
        """Look a parameter up in the table the drone sent while connecting.

        Args:
            name: Full parameter name, such as "lighthouse.method".

        Returns:
            True if the firmware has the parameter.

        Raises:
            ConnectionError: If the drone is disconnected.
        """
        group, _, parameter = name.partition(".")
        return self._cf.param.toc.get_element(group, parameter) is not None

    def prepare(self) -> bool:
        """Arm the motors if the Lighthouse deck is mounted and the battery is charged.

        Args:
            None.

        Returns:
            True when arming was requested, False if the drone is disconnected.

        Raises:
            NoLighthouseDeckException: If the firmware has not detected the deck.
            BatteryLevelError: If the battery is below the config's min_battery_v.
            RuntimeError: If telemetry is unavailable.
        """
        if not self.is_connected():
            return False
        self._check_deck()
        self._check_battery()
        return super().prepare()

    def _check_deck(self) -> None:
        """Read from the firmware whether it detected the Lighthouse deck at boot.

        Args:
            None.

        Returns:
            None.

        Raises:
            NoLighthouseDeckException: If the deck was not detected.
            KeyError: If the firmware does not know the Lighthouse deck.
        """
        if int(self._cf.param.get_value(LIGHTHOUSE_DECK_PARAMETER)) == 0:
            raise NoLighthouseDeckException(
                f"{self._info.id}: no Lighthouse deck detected, "
                "mount the Lighthouse positioning deck and restart the drone"
            )

    def _check_battery(self) -> None:
        """Compare the latest battery voltage with the configured minimum.

        Args:
            None.

        Returns:
            None.

        Raises:
            BatteryLevelError: If the voltage is below the minimum.
            RuntimeError: If telemetry is unavailable.
        """
        battery_v = self.get_readings().battery_v
        if battery_v < self._config.min_battery_v:
            raise BatteryLevelError(
                f"{self._info.id}: battery level too low = {battery_v:.3f} V, "
                f"should be at least = {self._config.min_battery_v:.3f} V"
            )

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
            duration_s = max(
                self._config.min_duration_s,
                abs(height - start.position.z) / self._config.flight_speed_m_s,
            )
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
            duration_s = max(
                self._config.min_duration_s, distance_m / self._config.flight_speed_m_s
            )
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
            duration_s = max(
                self._config.min_duration_s, abs(turn_deg) / self._config.yaw_rate_deg_s
            )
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
            duration_s = max(
                self._config.min_duration_s, self.get_position().z / self._config.flight_speed_m_s
            )
            self._commander.land(0.0, duration_s, yaw=None)
            self._command_wait.wait(duration_s + self._config.landing_margin_s)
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
            self._move(current.position, current.yaw, self._config.stop_duration_s)
            self._command_wait.interrupt()
