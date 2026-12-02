from cflib.positioning.position_hl_commander import PositionHlCommander

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneController import CflibDroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.data_model.Position import Position


class CflibLighthouseDroneController(CflibDroneController):
    def __init__(self, info: CflibDroneInfo):
        super().__init__(info)
        self._phc: PositionHlCommander | None = None  # created after connecting

    def takeoff(self, height: float) -> None: ...

    def goto(self, position: Position) -> None: ...

    def rotate(self, yaw: float) -> None: ...

    def land(self) -> None: ...

    def stop(self) -> None: ...

    def get_position(self) -> Position: ...

    def _sensors_ok(self) -> bool: ...

    def _log_variables(self) -> list[str]: ...
