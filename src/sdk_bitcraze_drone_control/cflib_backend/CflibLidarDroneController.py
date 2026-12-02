from cflib.positioning.motion_commander import MotionCommander

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneController import CflibDroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.data_model.Position import Position


class CflibLidarDroneController(CflibDroneController):
    def __init__(self, info: CflibDroneInfo):
        super().__init__(info)
        self._mc: MotionCommander | None = None  # created after connecting
        self._origin: Position | None = None  # start point, set in takeoff()

    def takeoff(self, height: float) -> None: ...

    def goto(self, position: Position) -> None: ...

    def rotate(self, yaw: float) -> None: ...

    def land(self) -> None: ...

    def stop(self) -> None: ...

    def get_position(self) -> Position: ...

    def _sensors_ok(self) -> bool: ...

    def _log_variables(self) -> list[str]: ...
