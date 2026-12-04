"""Fly to a point, or along steps, with the IMU alone: imu_hold.py with a moving hold
point.

The position is what imu_hold.py estimates from the tilt and the rotor drag (same
observer, same regulator, same arguments; see its help). The place held is not fixed:
START_DELAY into the hover it starts travelling from where the IMU believes the drone
is along straight legs (--steps f0.3 r0.3: forward, then right; or one leg to
--forward/--left, as in wall_fly_to.py), speeding up by --accel up to --speed and
slowing down the same way, still for --pause seconds at each corner. The regulator steers the thrust towards that moving point:
  a = -kp' * (position - point) - kd' * (speed - point speed) + point acceleration
then holds the last point for --hold seconds and lands.

The target is relative to where the drone is when the point starts moving: --forward
is where the nose points, --left its left. The IMU estimate drifts, so the drone ends
off the target by what the estimate drifted; the summary prints both what the IMU
believes and, when walls are in range, what the Multi-ranger measured.

The Multi-ranger, when on, only watches and keeps the drone safe: it lands when a wall
or the ceiling gets too close, when the walls see the drone more than MAX_ERROR off the
path, and at once when the target is too close to a wall seen at the start. Without
walls in range only the end of the hover stops it: fly low, in open space.
Ctrl+C cuts the motors at once (the drone falls).

uv run python experiments/imu_fly_to.py radio://0/80/2M --forward 0.3 --roll -1.4 --pitch 0.0
(the trim of drone 00240029-34344713-37393039 on 2026-12-04; each drone needs its own)
uv run python experiments/imu_fly_to.py --steps f0.3 r0.3 --mu <fitted> --hold 3
"""

import time

from drift_diagnosis import COLUMNS, check_args, make_parser
from imu_hold import (
    IMU_COLUMNS,
    ImuHold,
    add_hold_args,
    check_hold_args,
    fly_hold,
    notch_label,
    restore_notch,
    set_notch,
)
from wall_fly_to import POINT_COLUMNS, Path, PathCheck, add_path_args, path_from_args

MAX_HOVER = 30.0  # s, travel and hold together
MAX_TARGET = 1.0  # m on each axis: the IMU estimate drifts more the longer it flies
SPEED = 0.15  # m/s, the most the hold point travels
MAX_SPEED = 0.2  # m/s; imu_hold.py stops steering an axis whose estimate passes 0.3
START_DELAY = 1.0  # s of hover holding the lift-off point before the point moves
READY_WAIT = 2.0  # s after START_DELAY for the estimate to start, else it lands


class ImuFlyTo(PathCheck, ImuHold):
    """ImuHold whose hold point moves to the target; fly() calls correction()."""

    columns = COLUMNS + IMU_COLUMNS + POINT_COLUMNS
    need_walls = False

    def __init__(
        self,
        *args: object,
        path: Path,
        **kwargs: object,
    ) -> None:
        super().__init__(*args, path=path, **kwargs)
        self._path_start: float | None = None  # monotonic s
        self._origin = (0.0, 0.0)  # IMU position when the point starts moving
        # IMU position at the last setpoint of the hover: once the motors stop, the
        # estimate runs away (the ground's bump counts as speed), so the end is taken here
        self._hover_end: tuple[float, float] | None = None

    def correction(self) -> tuple[float, float]:
        now = time.monotonic()
        point = None
        with self._imu_lock:
            if self._hover_since is None:
                self._hover_since = now
            waited = now - self._hover_since
            if self._path_start is None and waited >= START_DELAY:
                if self._axes is not None:
                    self._path_start = now
                    self._origin = (self._axes[0].position, self._axes[1].position)
                    print(f"Flying {self.path.describe()}")
                elif waited >= START_DELAY + READY_WAIT and not self.stop_reason:
                    self.stop_reason = "the IMU estimate did not start"
            if self._path_start is not None:
                point, speed, accel = self.path.at(now - self._path_start)
                self._point = tuple(
                    (o + p, v, a)
                    for o, p, v, a in zip(self._origin, point, speed, accel, strict=True)
                )
                if self._phase == "hover":  # the phase of the setpoint before this one
                    self._hover_end = (self._axes[0].position, self._axes[1].position)
            output = self._output
        if point is not None:
            self.point = point
        return output

    def report(self) -> dict[str, object]:
        result = super().report()
        with self._imu_lock:
            end, origin = self._hover_end, self._origin
        if end is None:
            print("The point never started moving")
            return result
        print("At the end of the hover, what the IMU believes, against the target:")
        for name, position, o, target in zip(
            ("forward", "left"), end, origin, self.target, strict=True
        ):
            error = (position - o - target) * 100
            print(f"  {name:7} {(position - o) * 100:+6.1f} cm, error {error:+.1f} cm")
            result[f"imu_error_{name}_cm"] = round(error, 1)
        return result


def main() -> None:
    parser = make_parser(__doc__, MAX_HOVER, 0.0)
    parser.set_defaults(hover=None)
    add_path_args(parser)
    parser.set_defaults(speed=SPEED)
    add_hold_args(parser)
    args = parser.parse_args()
    path = path_from_args(parser, args, MAX_TARGET, MAX_SPEED)
    if args.hover is None:
        args.hover = round(START_DELAY + path.total + args.hold, 1)
    check_args(parser, args)
    check_hold_args(parser, args)
    print(f"Path: {path.describe()}; hover {args.hover} s")

    saved, rpm = set_notch(args.uri, args)
    notch = notch_label(args)
    print(f"Notch: {notch}")
    try:
        fly_hold(
            args,
            notch,
            rpm,
            prefix="imuflyto",
            hold=lambda *a, **k: ImuFlyTo(*a, path=path, **k),
            extra={
                "path": " ".join(args.steps or []) or f"{args.forward},{args.left}",
                "target_forward": path.points[-1][0],
                "target_left": path.points[-1][1],
                "speed": args.speed,
                "accel": args.accel,
                "pause": args.pause,
                "hold": args.hold,
            },
        )
    finally:
        if not args.keep_notch:
            restore_notch(args.uri, saved)


if __name__ == "__main__":
    main()
