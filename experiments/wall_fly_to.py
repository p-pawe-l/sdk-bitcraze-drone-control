"""Fly to a point, or along steps, measured against the walls: wall_hold.py with a
moving hold point.

There is no Flow deck, so the position comes from the Multi-ranger exactly as in
wall_hold.py (same observer, same gains, same safety). The place held is not fixed: it
travels from where the drone was in the first 0.2 s of the hover along straight legs,
on each speeding up by --accel up to --speed and slowing down the same way, and stays
--pause seconds at each corner. The regulator follows that moving point:
  tilt = kp * (drift - point) + kd * (speed - point speed) + tilt for the point's
         acceleration + the tilt that cancels the learned pull
then holds the last point for --hold seconds and lands.

Where to go, from the start of the hover (forward is where the nose points):
  --steps f0.3 r0.3        30 cm forward, then 30 cm to the right (f, b, l, r: forward,
                           back, left, right; each step from where the last one ended)
  --forward 0.3 --left -0.3  one straight leg there (here: diagonally)
Each axis the path moves along needs a wall on that axis within --max-range at the
start of the hover; a path that would bring the drone within MIN_WALL + MARGIN of a
wall it sees is refused (it lands at once). It lands early when it falls more than
MAX_ERROR behind the moving point. A broken sensor can be left out with --ignore.
Ctrl+C cuts the motors at once (the drone falls).

uv run python experiments/wall_fly_to.py radio://0/80/2M --steps f0.3 r0.3 --ignore back
uv run python experiments/wall_fly_to.py --forward 0.3 --left -0.4 --speed 0.1 --hold 8
"""

import argparse
import math
import time

from drift_diagnosis import (
    COLUMNS,
    MIN_CEILING,
    MIN_WALL,
    SIDES,
    Diagnosis,
    check_args,
    make_parser,
    run,
)
from wall_hold import KD, KP, MAX_TILT, STALE, ZERO_TIME, Axis, G, WallHold

MAX_HOVER = 30.0  # s, travel and hold together
MAX_TARGET = 1.5  # m on each axis
SPEED = 0.15  # m/s, the most the hold point travels
MAX_SPEED = 0.3  # m/s
ACCEL = 0.1  # m/s^2, about 0.6 degrees of tilt
MAX_ACCEL = 0.3  # m/s^2
HOLD = 5.0  # s at the target
MARGIN = 0.15  # m, kept on top of MIN_WALL when the target is checked
MAX_ERROR = 0.4  # m behind the moving point: lands
READY_WAIT = 1.0  # s after the zero time for the axes with a target to be measured
START_SLACK = 0.5  # s added to the hover for the wait above
PAUSE = 1.0  # s still at each corner of the path
MAX_STEPS = 10
STEP_AXES = {"f": (1.0, 0.0), "b": (-1.0, 0.0), "l": (0.0, 1.0), "r": (0.0, -1.0)}


def profile(t: float, distance: float, speed: float, accel: float) -> tuple[float, float, float]:
    """Distance, speed and acceleration along the line `t` seconds after the start."""
    if distance <= 0 or t <= 0:
        return 0.0, 0.0, 0.0
    peak = min(speed, math.sqrt(accel * distance))  # short trips never reach `speed`
    ramp = peak / accel
    ramp_distance = peak * ramp / 2
    cruise = (distance - 2 * ramp_distance) / peak
    if t < ramp:
        return accel * t * t / 2, accel * t, accel
    if t < ramp + cruise:
        return ramp_distance + peak * (t - ramp), peak, 0.0
    left = 2 * ramp + cruise - t
    if left > 0:
        return distance - accel * left * left / 2, accel * left, -accel
    return distance, 0.0, 0.0


def travel_time(distance: float, speed: float, accel: float) -> float:
    if distance <= 0:
        return 0.0
    peak = min(speed, math.sqrt(accel * distance))
    return distance / peak + peak / accel


class Path:
    """Straight legs from (0, 0) through `points` (m forward, left), the drone still for
    `pause` s at each corner; at(t) says where the hold point is t s after the start."""

    def __init__(
        self, points: list[tuple[float, float]], speed: float, accel: float, pause: float
    ) -> None:
        self.points = points
        self._speed, self._accel = speed, accel
        # (start, distance, direction, start time) of each leg
        self._legs: list[tuple[tuple[float, float], float, tuple[float, float], float]] = []
        t, here = 0.0, (0.0, 0.0)
        for i, point in enumerate(points):
            dx, dy = point[0] - here[0], point[1] - here[1]
            distance = math.hypot(dx, dy)
            direction = (dx / distance, dy / distance) if distance else (0.0, 0.0)
            self._legs.append((here, distance, direction, t))
            t += travel_time(distance, speed, accel) + (pause if i < len(points) - 1 else 0.0)
            here = point
        self.total = t  # s until the last point is reached
        self.length = sum(leg[1] for leg in self._legs)

    def at(self, t: float) -> tuple[tuple[float, float], ...]:
        """Position (m), speed (m/s), acceleration (m/s^2): each forward and left."""
        for (x, y), distance, (dx, dy), start in reversed(self._legs):
            if t >= start:
                s, v, a = profile(t - start, distance, self._speed, self._accel)
                return (x + s * dx, y + s * dy), (v * dx, v * dy), (a * dx, a * dy)
        return (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)

    def extent(self, axis: int) -> tuple[float, float]:
        """The furthest the path goes on one axis (0 forward, 1 left): back, ahead."""
        values = [0.0, *(point[axis] for point in self.points)]
        return min(values), max(values)

    def describe(self) -> str:
        corners = " -> ".join(f"({f:+.2f}, {lf:+.2f})" for f, lf in self.points)
        return f"{corners} m (forward, left), {self.length:.2f} m in {self.total:.1f} s"


def parse_steps(steps: list[str]) -> list[tuple[float, float]]:
    """["f0.3", "r0.3"] -> [(0.3, 0.0), (0.3, -0.3)]: where each step ends."""
    points, here = [], (0.0, 0.0)
    for step in steps:
        side, number = step[:1].lower(), step[1:]
        if side not in STEP_AXES:
            raise ValueError(f"{step!r}: a step starts with f, b, l or r")
        try:
            metres = float(number)
        except ValueError:
            raise ValueError(f"{step!r}: after the letter comes the distance in m") from None
        if metres <= 0:
            raise ValueError(f"{step!r}: the distance must be above 0")
        dx, dy = STEP_AXES[side]
        here = (here[0] + dx * metres, here[1] + dy * metres)
        points.append(here)
    return points


def add_path_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--steps", nargs="+", metavar="STEP", help="e.g. f0.3 r0.3: forward, then right"
    )
    parser.add_argument("--forward", type=float, default=0.0, help="m, + is where the nose points")
    parser.add_argument("--left", type=float, default=0.0, help="m, + is the drone's left")
    parser.add_argument("--speed", type=float, default=SPEED, help="m/s, at most")
    parser.add_argument("--accel", type=float, default=ACCEL, help="m/s^2")
    parser.add_argument("--pause", type=float, default=PAUSE, help="s still at each corner")
    parser.add_argument("--hold", type=float, default=HOLD, help="s at the last point")


def path_from_args(
    parser: argparse.ArgumentParser,
    args: argparse.Namespace,
    max_target: float,
    max_speed: float,
) -> Path:
    """Checks what add_path_args() added and builds the path."""
    if args.steps and (args.forward or args.left):
        parser.error("give --steps or --forward/--left, not both")
    if args.steps:
        if len(args.steps) > MAX_STEPS:
            parser.error(f"at most {MAX_STEPS} steps")
        try:
            points = parse_steps(args.steps)
        except ValueError as error:
            parser.error(f"--steps {error}")
    elif args.forward or args.left:
        points = [(args.forward, args.left)]
    else:
        parser.error("say where to go: --steps or --forward/--left")
    if not all(abs(c) <= max_target for point in points for c in point):
        parser.error(f"the path must stay within +-{max_target} m of the start on each axis")
    if not 0 < args.speed <= max_speed:
        parser.error(f"--speed must be above 0 and at most {max_speed} m/s")
    if not 0 < args.accel <= MAX_ACCEL:
        parser.error(f"--accel must be above 0 and at most {MAX_ACCEL} m/s^2")
    if args.hold < 0 or args.pause < 0:
        parser.error("--hold and --pause must not be negative")
    return Path(points, args.speed, args.accel, args.pause)


POINT_COLUMNS = ["point_forward_cm", "point_left_cm"]  # where the drone should be


class PathCheck:
    """Mixed into a Diagnosis: checks the drift the walls see against the moving point,
    and the target against the walls seen at the start; logs the point; reports the error.

    The regulator sets `point` (m forward, left, from the start of the path)."""

    need_walls = True  # each axis with a target must have a wall at the start

    def __init__(self, *args: object, path: Path, **kwargs: object) -> None:
        super().__init__(*args, **kwargs)
        self.path = path
        self.target = path.points[-1]  # m forward, left
        self.point = (0.0, 0.0)
        self._checked = False

    def _extra_values(self) -> list[object]:
        return [*super()._extra_values(), *(round(p * 100, 1) for p in self.point)]

    def too_close(self) -> bool:
        with self._lock:
            walls = dict(self._walls)
            drift = self._drift
            reference = self._reference
        if reference is not None and not self._checked:
            self._checked = True
            if problem := self._check_target(reference):
                self.stop_reason = problem
        for side in SIDES[:4]:
            if (wall := walls[side]) is not None and wall < MIN_WALL:
                self.stop_reason = f"{side} wall at {wall:.2f} m"
        if walls["up"] is not None and walls["up"] < MIN_CEILING:
            self.stop_reason = f"ceiling at {walls['up']:.2f} m"
        for d, p in zip(drift, self.point, strict=True):
            if d is not None and abs(d - p) > MAX_ERROR:
                self.stop_reason = f"walls: more than {MAX_ERROR} m off the path"
        return bool(self.stop_reason)

    def _check_target(self, reference: dict[str, float]) -> str:
        """Why the path cannot be flown, or "" when it can."""
        for axis, ahead, behind in ((0, "front", "back"), (1, "left", "right")):
            most_behind, most_ahead = self.path.extent(axis)
            if most_behind == most_ahead == 0:
                continue
            if self.need_walls and ahead not in reference and behind not in reference:
                return f"no {ahead}/{behind} wall at the start: cannot measure that axis"
            for side, reach in ((ahead, most_ahead), (behind, -most_behind)):
                if reach > 0 and side in reference and reference[side] - reach < MIN_WALL + MARGIN:
                    return f"{side} wall at {reference[side]:.2f} m: the path goes too close to it"
        return ""

    def report(self) -> dict[str, object]:
        result = super().report()
        col = {name: self.columns.index(name) for name in self.columns}
        hover = [row for row in self.all_rows if row[col["phase"]] == "hover"]
        print("Measured from the walls, at the end of each stop:")
        for n, corner in enumerate(self.path.points, 1):
            wanted = [round(c * 100, 1) for c in corner]
            at = [
                row
                for row in hover
                if [row[col["point_forward_cm"]], row[col["point_left_cm"]]] == wanted
            ]
            last = n == len(self.path.points)
            print(f"  point {n} ({wanted[0]:+.0f}, {wanted[1]:+.0f} cm):", end="")
            if not at:
                print(" not reached")
                continue
            for axis, target in zip(("forward", "left"), wanted, strict=True):
                value = at[-1][col[f"drift_{axis}_cm"]]
                if value is None:
                    print(f"  {axis} not measured", end="")
                    continue
                error = value - target
                print(f"  {axis} {value:+.1f} (error {error:+.1f})", end="")
                if last:
                    result[f"error_{axis}_cm"] = round(error, 1)
            print(" cm")
        return result


class FlyToDiagnosis(PathCheck, Diagnosis):
    """The Diagnosis of drift_diagnosis.py with the checks of PathCheck."""

    columns = COLUMNS + POINT_COLUMNS


class FlyTo(WallHold):
    """WallHold whose hold point moves to the target; fly() calls correction()."""

    def __init__(
        self,
        diagnosis: FlyToDiagnosis,
        trim: tuple[float, float],
        gains: tuple[float, float, float],
    ) -> None:
        super().__init__(diagnosis, trim, *gains)
        self._fly_to = diagnosis
        self._path = diagnosis.path
        self._first: float | None = None  # first call: the hover started
        self._start: float | None = None  # the point starts moving
        self._point = (0.0, 0.0)
        self._point_speed = (0.0, 0.0)
        self._point_accel = (0.0, 0.0)

    def correction(self) -> tuple[float, float]:
        now = time.monotonic()
        if self._first is None:
            self._first = now
        needed = [
            axis
            for i, axis in enumerate((self._forward, self._left))
            if self._path.extent(i) != (0.0, 0.0)
        ]
        if self._start is None:
            if all(axis.ready for axis in needed) and (self._forward.ready or self._left.ready):
                self._start = now
                print(f"Flying {self._path.describe()}")
            elif now - self._first > ZERO_TIME + READY_WAIT and not self._fly_to.stop_reason:
                self._fly_to.stop_reason = "the walls of the target's axis are not measured"
        if self._start is not None:
            self._point, self._point_speed, self._point_accel = self._path.at(now - self._start)
            self._fly_to.point = self._point
        return super().correction()

    def _tilt(self, axis: Axis, trim: float, now: float) -> float:
        if not axis.ready:
            return 0.0
        i = 0 if axis is self._forward else 1
        # the pull minus what the trim gives, plus the tilt that gives the point's acceleration
        tilt = axis.pull_tilt() - trim - math.degrees(self._point_accel[i] / G)
        if now - axis.last_reading < STALE:
            tilt += self._kp * (axis.drift - self._point[i])
            tilt += self._kd * (axis.speed - self._point_speed[i])
        return max(-self._max_tilt, min(self._max_tilt, tilt))


def main() -> None:
    parser = make_parser(__doc__, MAX_HOVER, 0.0)
    parser.set_defaults(hover=None)
    add_path_args(parser)
    parser.add_argument("--kp", type=float, default=KP, help="deg per m off the point")
    parser.add_argument("--kd", type=float, default=KD, help="deg per m/s off the point's speed")
    parser.add_argument("--max-tilt", type=float, default=MAX_TILT, help="deg added at most")
    args = parser.parse_args()
    path = path_from_args(parser, args, MAX_TARGET, MAX_SPEED)
    if not 0 < args.max_tilt <= 5:
        parser.error("--max-tilt must be above 0 and at most 5 degrees")
    if min(args.kp, args.kd) < 0:
        parser.error("--kp and --kd must not be negative")
    if args.hover is None:
        args.hover = round(ZERO_TIME + START_SLACK + path.total + args.hold, 1)
    check_args(parser, args)

    print(f"Path: {path.describe()}; hover {args.hover} s")
    run(
        args,
        "flyto",
        correct=lambda diagnosis, roll, pitch: (
            FlyTo(diagnosis, (roll, pitch), (args.kp, args.kd, args.max_tilt)).correction
        ),
        extra={
            "path": " ".join(args.steps or []) or f"{args.forward},{args.left}",
            "target_forward": path.points[-1][0],
            "target_left": path.points[-1][1],
            "speed": args.speed,
            "accel": args.accel,
            "pause": args.pause,
            "hold": args.hold,
            "kp": args.kp,
            "kd": args.kd,
            "max_tilt": args.max_tilt,
        },
        zero_time=ZERO_TIME,
        make=lambda monitor, max_range, zero_time: FlyToDiagnosis(
            monitor, max_range, zero_time, path=path
        ),
    )


if __name__ == "__main__":
    main()
