import threading
import time
from abc import ABC

from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.user_api.PathPlanner import PathPlanner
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
    """Connection and readings shared by the cflib controllers.

    Flight commands block until the move is done (Drone runs them in a thread).
    """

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
