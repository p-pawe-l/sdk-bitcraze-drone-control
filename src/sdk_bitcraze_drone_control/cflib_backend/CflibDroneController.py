from abc import ABC, abstractmethod

from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings


class CflibDroneController(DroneController, ABC):
    def __init__(self, info: CflibDroneInfo):
        self._info = info
        self._scf: SyncCrazyflie | None = None  # created in connect()
        self._log: LogConfig | None = None  # cflib variable logging config

    def connect(self, timeout: float) -> None: ...

    def disconnect(self) -> None: ...

    def is_connected(self) -> bool: ...

    def prepare(self) -> bool: ...

    def get_readings(self) -> SensorReadings: ...

    @abstractmethod
    def _sensors_ok(self) -> bool: ...

    @abstractmethod
    def _log_variables(self) -> list[str]: ...
