import threading

from cflib.positioning.position_hl_commander import PositionHlCommander

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneController import CflibDroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.data_model.Position import Position


class CflibLighthouseDroneController(CflibDroneController):
    def __init__(self, info: CflibDroneInfo):
        super().__init__(info)
        self._phc: PositionHlCommander | None = None  # created after connecting
        self._stopped = threading.Event()

    def _lazy_init(self):
        self._set_up_firmware()

    def connect(self, timeout: float) -> None:
        super().connect(timeout)
        try:
            self._lazy_init()
        except BaseException:
            self.disconnect()
            raise

    @property
    def _commander(self):
        if self._phc is None:
            raise RuntimeError(f"{self._info.id}: not flying, take off first")
        return self._phc

    def prepare(self) -> bool:
        return super().prepare()

    def takeoff(self, height: float) -> None:
        p = self.get_position()
        self._phc = PositionHlCommander(self._scf, x=p.x, y=p.y, z=p.z, default_height=height)
        self._commander.take_off(height)

    def goto(self, position: Position) -> None:
        self._stopped.clear()
        self._commander.go_to(position.x, position.y, position.z)
        if self._stopped.is_set():
            self._sync_position()

    def rotate(self, yaw: float) -> None:
        raise NotImplementedError

    def land(self) -> None:
        self._commander.land()

    def stop(self) -> None:
        if self._phc is None:
            raise
        p = self.get_position()
        self._cf.high_level_commander.go_to(p.x, p.y, p.z, 0, 0, 1.0)
        self._stopped.set()

    def get_position(self) -> Position:
        with self._values_lock:
            values = dict(self._values)
        return Position(
            values["stateEstimate.x"], values["stateEstimate.y"], values["stateEstimate.z"]
        )

    def _sensors_ok(self) -> bool: ...

    def _log_variables(self) -> list[str]: ...

    def _sync_position(self):
        p = self.get_position()
        self._commander._x, self._commander._y, self._commander._z = p.x, p.y, p.z

    def _set_up_firmware(self):
        self._cf.param.set_value("lighthouse.method", 0)
