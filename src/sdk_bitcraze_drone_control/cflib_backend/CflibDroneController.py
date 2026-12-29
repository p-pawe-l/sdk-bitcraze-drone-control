import logging
import threading
import time
from abc import ABC
from collections.abc import Mapping
from typing import ClassVar

from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.exceptions.BatteryLevelError import BatteryLevelError
from sdk_bitcraze_drone_control.cflib_backend.exceptions.NoRequiredDeckException import (
    NoRequiredDeckException,
)
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings

logger = logging.getLogger(__name__)

LOG_PERIOD_MS = 100
STATE_VARIABLES = [
    "stateEstimate.x",
    "stateEstimate.y",
    "stateEstimate.z",
    "stateEstimate.yaw",
    "pm.vbat",
]


class CflibDroneController(DroneController, ABC):
    """Connection and readings shared by the cflib controllers.

    Flight commands block until the move is done (Drone runs them in a thread).
    Each controller names the firmware values lazy_init() sets by default and the deck
    parameters _check_deck() requires.
    """

    DEFAULT_FIRMWARE_VALUES: ClassVar[Mapping[str, float]] = {}
    REQUIRED_DECK_PARAMETERS: ClassVar[tuple[str, ...]] = ()

    def __init__(self, info: CflibDroneInfo):
        self._info = info
        self._scf: SyncCrazyflie | None = None  # created in connect()
        self._log: LogConfig | None = None  # cflib variable logging config
        self._values: dict[str, float] = {}  # latest value of every logged variable
        self._values_time: float | None = None  # when the latest packet arrived
        self._values_lock = threading.Lock()  # written by cflib's thread, read by ours
        self._first_packet = threading.Event()

    @property
    def _cf(self) -> Crazyflie:
        if self._scf is None:
            raise ConnectionError(f"{self._info.id}: not connected")
        return self._scf.cf

    def connect(self, timeout: float) -> None:
        self._scf = SyncCrazyflie(self._info.uri, cf=Crazyflie(rw_cache="./cache"))
        self._scf.open_link()

        self._log = LogConfig(name="state", period_in_ms=LOG_PERIOD_MS)
        for name in STATE_VARIABLES:
            self._log.add_variable(name, "float")
        self._cf.log.add_config(self._log)
        self._log.data_received_cb.add_callback(self._on_log_data)
        self._log.start()

        if not self._first_packet.wait(timeout):
            self.disconnect()
            raise TimeoutError(f"{self._info.id}: no sensor data within {timeout} s")

    def disconnect(self) -> None:
        if self._log is not None:
            self._log.stop()
            self._log = None
        if self._scf is not None:
            self._cf.supervisor.send_arming_request(False)
            self._scf.close_link()
            self._scf = None

    def is_connected(self) -> bool:
        return self._scf is not None and self._scf.is_link_open()

    def lazy_init(self, values: Mapping[str, float] | None = None) -> None:
        """Set firmware parameters on the connected drone.

        Nothing calls this automatically: call it after every connect(), before prepare().
        The given values replace the controller's DEFAULT_FIRMWARE_VALUES, they are not
        merged. Parameters the firmware does not have are skipped with a warning.

        Args:
            values: Firmware values by full parameter name, such as "lighthouse.method";
                DEFAULT_FIRMWARE_VALUES when omitted.

        Returns:
            None.

        Raises:
            ConnectionError: If the drone is disconnected.
            AttributeError: If the firmware marks one of the parameters as read-only.
        """
        if values is None:
            values = self.DEFAULT_FIRMWARE_VALUES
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

    def _check_deck(self) -> None:
        """Read from the firmware whether it detected every required deck at boot.

        Args:
            None.

        Returns:
            None.

        Raises:
            NoRequiredDeckException: If any deck in REQUIRED_DECK_PARAMETERS was not detected.
            KeyError: If the firmware does not know one of the deck parameters.
        """
        missing_decks = [
            deck_parameter
            for deck_parameter in self.REQUIRED_DECK_PARAMETERS
            if int(self._cf.param.get_value(deck_parameter)) == 0
        ]
        if missing_decks:
            raise NoRequiredDeckException(self._info.deck_type, missing_decks)

    def _check_battery(self, min_battery_v: float) -> None:
        """Compare the latest battery voltage with a minimum.

        Args:
            min_battery_v: The lowest voltage a flight may start with.

        Returns:
            None.

        Raises:
            BatteryLevelError: If the voltage is below the minimum.
            RuntimeError: If telemetry is unavailable.
        """
        battery_v = self.get_readings().battery_v
        if battery_v < min_battery_v:
            raise BatteryLevelError(
                f"{self._info.id}: battery level too low = {battery_v:.3f} V, "
                f"should be at least = {min_battery_v:.3f} V"
            )

    def prepare(self) -> bool:
        """Arms the drone: the Crazyflie 2.1 Brushless does not spin its motors otherwise."""
        if not self.is_connected():
            return False
        self._cf.supervisor.send_arming_request(True)
        time.sleep(1.0)
        return True

    def get_position(self) -> Position:
        return self.get_readings().position

    def get_readings(self) -> SensorReadings:
        with self._values_lock:
            values = dict(self._values)
            received = self._values_time
        if received is None:
            raise RuntimeError(f"{self._info.id}: no sensor data received yet")
        return SensorReadings(
            timestamp=received,
            position=Position(
                values["stateEstimate.x"], values["stateEstimate.y"], values["stateEstimate.z"]
            ),
            yaw=values["stateEstimate.yaw"],
            battery_v=values["pm.vbat"],
            ranges={},
        )

    def _on_log_data(self, timestamp: int, data: dict[str, float], config: LogConfig) -> None:
        with self._values_lock:
            self._values.update(data)
            self._values_time = time.time()
        self._first_packet.set()
