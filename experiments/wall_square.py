"""test lab
"""

from drift_diagnosis import check_args, make_parser, run
from wall_fly_to import (
    ACCEL,
    MAX_HOVER,
    MAX_SPEED,
    PAUSE,
    SPEED,
    START_SLACK,
    FlyTo,
    FlyToDiagnosis,
    Path,
)
from wall_hold import KD, KP, MAX_TILT, ZERO_TIME

SIDE = 0.5  # m
MAX_SIDE = 0.5  # m, a longer one does not fit in MAX_HOVER
SETTLE = 4.0  # s, the recorded hovers were steady after this long
HOLD = 2.0  # s in the last corner, before landing


class SettledPath(Path):
    """A Path whose first leg starts `settle` seconds late: the drone calms down first."""

    def __init__(
        self,
        points: list[tuple[float, float]],
        speed: float,
        accel: float,
        pause: float,
        settle: float,
    ) -> None:
        super().__init__(points, speed, accel, pause)
        self._settle = settle
        self.total += settle

    def at(self, t: float) -> tuple[tuple[float, float], ...]:
        return super().at(t - self._settle)


def square(side: float, right: bool) -> list[tuple[float, float]]:
    """The corners in the order flown (m forward, left); the last one is the start."""
    across = -side if right else side
    return [(side, 0.0), (side, across), (0.0, across), (0.0, 0.0)]


def main() -> None:
    parser = make_parser(__doc__, MAX_HOVER, 0.0)
    parser.set_defaults(hover=None, auto_trim=True)
    parser.add_argument("--side", type=float, default=SIDE, help=f"m, at most {MAX_SIDE}")
    parser.add_argument("--right", action="store_true", help="the square is to the right")
    parser.add_argument("--speed", type=float, default=SPEED, help="m/s, at most")
    parser.add_argument("--pause", type=float, default=PAUSE, help="s still at each corner")
    parser.add_argument("--settle", type=float, default=SETTLE, help="s of hover before the square")
    args = parser.parse_args()
    if not 0 < args.side <= MAX_SIDE:
        parser.error(f"--side must be above 0 and at most {MAX_SIDE} m")
    if not 0 < args.speed <= MAX_SPEED:
        parser.error(f"--speed must be above 0 and at most {MAX_SPEED} m/s")
    if min(args.pause, args.settle) < 0:
        parser.error("--pause and --settle must not be negative")
    path = SettledPath(square(args.side, args.right), args.speed, ACCEL, args.pause, args.settle)
    if args.hover is None:
        args.hover = round(ZERO_TIME + START_SLACK + path.total + HOLD, 1)
    check_args(parser, args)

    print(f"Square: {path.describe()}; hover {args.hover} s")
    run(
        args,
        "square",
        correct=lambda diagnosis, roll, pitch: (
            FlyTo(diagnosis, (roll, pitch), (KP, KD, MAX_TILT)).correction
        ),
        extra={
            "side": args.side,
            "right": args.right,
            "speed": args.speed,
            "pause": args.pause,
            "settle": args.settle,
        },
        zero_time=ZERO_TIME,
        make=lambda monitor, max_range, zero_time: FlyToDiagnosis(
            monitor, max_range, zero_time, path=path
        ),
    )


if __name__ == "__main__":
    main()
