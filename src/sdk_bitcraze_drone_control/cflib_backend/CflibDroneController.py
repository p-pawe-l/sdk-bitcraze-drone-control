import threading
import time
from abc import ABC

from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig

from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibConnection import CflibConnection
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings

LOG_PERIOD_MS = 100
STATE_VARIABLES = [
    "stateEstimate.x",
    "stateEstimate.y",
    "stateEstimate.z",
    "stateEstimate.yaw",
    "pm.vbat",
]


class CflibDroneController(DroneController, ABC):
    """Telemetry and arming shared by the cflib controllers.

    Flight commands block until the move is done (Drone runs them in a thread).
    """

    def __init__(self, info: CflibDroneInfo, connection: CflibConnection) -> None:
        """Take over an open connection with the drone.

        Args:
            info: Address of the drone.
            connection: Open link; disconnect() closes it.

        Returns:
            None.

        Raises:
            None.
        """
        self._info = info
        self._connection = connection
        self._log: LogConfig | None = None  # cflib variable logging config
        self._values: dict[str, float] = {}  # latest value of every logged variable
        self._values_time: float | None = None  # when the latest packet arrived
        self._values_lock = threading.Lock()  # written by cflib's thread, read by ours
        self._first_packet = threading.Event()

    @property
    def _cf(self) -> Crazyflie:
        """Get the cflib interface of the connected drone.

        Args:
            None.

        Returns:
            The Crazyflie behind the connection.

        Raises:
            ConnectionError: If the connection is closed or the link is lost.
        """
        if not self._connection.is_open():
            raise ConnectionError(f"{self._info.id}: not connected")
        return self._connection.cf

    def start(self, timeout: float) -> None:
        """Start telemetry and wait until the drone sends the first readings.

        Args:
            timeout: Seconds to wait for the first packet.

        Returns:
            None.

        Raises:
            ConnectionError: If the connection is not open.
            TimeoutError: If no packet arrives in time.
        """
        self._log = LogConfig(name="state", period_in_ms=LOG_PERIOD_MS)
        for name in STATE_VARIABLES:
            self._log.add_variable(name, "float")
        self._cf.log.add_config(self._log)
        self._log.data_received_cb.add_callback(self._on_log_data)
        self._log.start()

        if not self._first_packet.wait(timeout):
            raise TimeoutError(f"{self._info.id}: no sensor data within {timeout} s")

    def disconnect(self) -> None:
        """Stop telemetry, disarm the motors and close the connection.

        Args:
            None.

        Returns:
            None.

        Raises:
            None.
        """
        if self._log is not None:
            self._log.stop()
            self._log = None
        if self._connection.is_open():
            self._connection.cf.supervisor.send_arming_request(False)
        self._connection.close()

    def is_connected(self) -> bool:
        """Check whether commands can reach the drone.

        Args:
            None.

        Returns:
            True while the connection is open.

        Raises:
            None.
        """
        return self._connection.is_open()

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
