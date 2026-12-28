from typing import NamedTuple

from sdk_bitcraze_drone_control.cflib_backend.lidar.MotionProfile import MotionProfile
from sdk_bitcraze_drone_control.cflib_backend.lidar.WallRegulator import AxisTarget
from sdk_bitcraze_drone_control.data_model.Position import Position


class HoldPointTargets(NamedTuple):
    forward: AxisTarget
    left: AxisTarget
    height: float


class HoldPoint:
    def __init__(self, start: Position, now: float) -> None:
        self._start = start
        self._direction = (0.0, 0.0, 0.0)
        self._profile = MotionProfile(0.0)
        self._started_at = now

    def move_to(self, destination: Position, now: float) -> float:
        self._start = self.position_at(now)
        distance = self._start.distance_to(destination)
        self._direction = (
            (
                (destination.x - self._start.x) / distance,
                (destination.y - self._start.y) / distance,
                (destination.z - self._start.z) / distance,
            )
            if distance > 0
            else (0.0, 0.0, 0.0)
        )
        self._profile = MotionProfile(distance)
        self._started_at = now
        return self._profile.total_seconds

    def stay(self, now: float) -> None:
        self._start = self.position_at(now)
        self._direction = (0.0, 0.0, 0.0)
        self._profile = MotionProfile(0.0)

    def position_at(self, now: float) -> Position:
        targets = self.targets_at(now)
        return Position(targets.forward.position, targets.left.position, targets.height)

    def targets_at(self, now: float) -> HoldPointTargets:
        motion = self._profile.at(now - self._started_at)
        along_x, along_y, along_z = self._direction
        return HoldPointTargets(
            forward=AxisTarget(
                self._start.x + along_x * motion.distance,
                along_x * motion.speed,
                along_x * motion.acceleration,
            ),
            left=AxisTarget(
                self._start.y + along_y * motion.distance,
                along_y * motion.speed,
                along_y * motion.acceleration,
            ),
            height=self._start.z + along_z * motion.distance,
        )
