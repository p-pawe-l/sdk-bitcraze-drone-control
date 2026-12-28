from cflib.positioning.motion_commander import MotionCommander

from sdk_bitcraze_drone_control.cflib_backend.CflibConnection import CflibConnection
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneController import CflibDroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.data_model.Position import Position

VELOCITY = 0.3  # m/s, kept low for the first flights


class CflibLidarDroneController(CflibDroneController):
    """Flow deck drone flown with cflib's MotionCommander.

    Positions are relative: taking off resets them, so (0, 0) is where the drone
    took off. The drone never turns, so its own axes stay the same as the
    position axes (x forward, y left).
    """

    def __init__(self, info: CflibDroneInfo, connection: CflibConnection) -> None:
        """Create a grounded controller on an open connection.

        Args:
            info: Address of the drone.
            connection: Open link; disconnect() closes it.

        Returns:
            None.

        Raises:
            None.
        """
        super().__init__(info, connection)
        self._mc: MotionCommander | None = None  # created at takeoff

    def takeoff(self, height: float) -> None:
        self._mc = MotionCommander(self._cf, default_height=height)
        self._mc.take_off(height, VELOCITY)  # blocks until the height is reached

    def goto(self, position: Position) -> None:
        p = self.get_position()
        self._commander().move_distance(
            position.x - p.x, position.y - p.y, position.z - p.z, VELOCITY
        )

    def rotate(self, yaw: float) -> None:
        raise NotImplementedError("rotate is not supported by the prototype")

    def land(self) -> None:
        if self._mc is not None:
            self._mc.land(VELOCITY)  # blocks until the motors are off
            self._mc = None

    def stop(self) -> None:
        """Hovers in place. A move already running finishes first (MotionCommander blocks)."""
        if self._mc is not None:
            self._mc.stop()

    def _commander(self) -> MotionCommander:
        if self._mc is None:
            raise RuntimeError(f"{self._info.id}: not flying, take off first")
        return self._mc
