"""Hover that holds its place against the walls: it tilts against the drift.

Like drift_diagnosis.py (same live plot, same records, same safety), but the drift,
measured by the Multi-ranger, steers the drone back.

The Multi-ranger measures only 10 times a second and a little late, so a speed taken
from its readings alone is late too, and a late speed makes the drone swing. Between
two readings an observer therefore predicts the motion from the tilt the drone measures
(a tilt of 1 degree accelerates it by about 0.17 m/s^2, as the recorded flights showed),
and each reading corrects that prediction. The observer also learns the steady pull that
the trim leaves, so the drone tilts against it from then on.

On each axis, added to the trim and limited to --max-tilt:
  tilt = kp * drift + kd * speed + the tilt that cancels the learned pull
Forward drift pitches the nose up (back), left drift rolls right. The place held is
where the drone was in the first 0.2 s of the hover. An axis whose walls are out of
range keeps only the trim and the learned pull.

A drone that swings back and forth needs a higher --kd or a lower --kp; one that comes
back slowly, a higher --kp. Ctrl+C cuts the motors at once (the drone falls).

uv run python experiments/wall_hold.py radio://0/80/2M --hover 10 --pitch 0.7 --roll -1.1
(that trim cancels the steady pull the flights of 2026-12-03 showed)
"""

import math
import time

from drift_diagnosis import Diagnosis, check_args, make_parser, run

MAX_HOVER = 20.0  # s
ZERO_TIME = 0.2  # s at the start of the hover: the place to hold
G = 9.81  # m/s^2
# Tuned in a simulation fitted to the flights of 2026-12-03 (Multi-ranger about 0.25 s late).
KP = 6.0  # deg per m of drift
KD = 14.0  # deg per m/s
MAX_TILT = 3.0  # deg, the most the correction may add to the trim, pull included
# How strongly each reading corrects the prediction: position, speed, pull.
OBSERVER = (0.3, 0.5, 0.6)
MAX_PULL = 3.0  # deg, the most pull the observer may learn (as much as a trim may be)
LATENCY = 0.15  # s, a reading tells where the drone was this long ago
STALE = 0.5  # s without a reading: the axis is no longer steered by its drift
MAX_STEP = 0.1  # s, a longer pause between setpoints is not predicted over


class Axis:
    """Drift, speed and steady pull on one axis, from the tilt and the wall readings."""

    def __init__(self, trim: float) -> None:
        self.drift = 0.0  # m
        self.speed = 0.0  # m/s
        # m/s^2, what pushes the drone when it is level; at first: what the trim cancels
        self.pull = G * math.radians(trim)
        self.ready = False
        self.last_reading = -math.inf  # monotonic s
        self._past: list[tuple[float, float]] = []  # (time, drift predicted then)

    def predict(self, now: float, tilt: float, step: float) -> None:
        """`tilt` in degrees, positive pushes towards negative drift."""
        if not self.ready:
            return
        accel = -G * math.radians(tilt) + self.pull
        self.drift += self.speed * step + accel * step * step / 2
        self.speed += accel * step
        self._past.append((now, self.drift))
        self._past = [p for p in self._past if p[0] >= now - 2 * LATENCY]

    def correct(self, now: float, measured: float, jump: bool) -> None:
        self.last_reading = now
        if not self.ready or jump:  # start, or other walls: take the reading as it is
            self.drift, self.ready = measured, True
            self._past.clear()
            return
        # the reading is LATENCY old: compare it with what was predicted for then
        then = [drift for t, drift in self._past if t <= now - LATENCY]
        error = measured - (then[-1] if then else self.drift)
        gain_drift, gain_speed, gain_pull = OBSERVER
        self.drift += gain_drift * error
        self.speed += gain_speed * error
        most = G * math.radians(MAX_PULL)
        self.pull = max(-most, min(most, self.pull + gain_pull * error))

    def pull_tilt(self) -> float:
        """Degrees of tilt that cancel the pull."""
        return math.degrees(self.pull / G)


class WallHold:
    """The regulator: fly() calls correction() before every setpoint, 50 times a second."""

    def __init__(
        self,
        diagnosis: Diagnosis,
        trim: tuple[float, float],
        kp: float,
        kd: float,
        max_tilt: float,
    ) -> None:
        self._diagnosis = diagnosis
        self._trim_roll, self._trim_pitch = trim
        self._kp, self._kd, self._max_tilt = kp, kd, max_tilt
        self._forward, self._left = Axis(self._trim_pitch), Axis(self._trim_roll)
        self._readings = 0
        self._jumps = 0
        self._last: float | None = None
        self._output = (0.0, 0.0)

    def correction(self) -> tuple[float, float]:
        """Roll and pitch added to the trim, in degrees.

        Positive roll moves right, positive pitch moves back.
        """
        now = time.monotonic()
        step = 0.0 if self._last is None else min(now - self._last, MAX_STEP)
        self._last = now
        roll, pitch = self._diagnosis.angles()
        self._forward.predict(now, pitch, step)
        self._left.predict(now, roll, step)

        readings, jumps, (forward, left) = self._diagnosis.reading()
        if readings == self._readings:  # nothing new from the walls: keep the last tilt
            return self._output
        jump = jumps != self._jumps
        self._readings, self._jumps = readings, jumps
        for axis, measured in ((self._forward, forward), (self._left, left)):
            if measured is not None:
                axis.correct(now, measured, jump)
        self._output = (
            self._tilt(self._left, self._trim_roll, now),
            self._tilt(self._forward, self._trim_pitch, now),
        )
        return self._output

    def _tilt(self, axis: Axis, trim: float, now: float) -> float:
        if not axis.ready:
            return 0.0
        tilt = axis.pull_tilt() - trim  # the trim already gives part of it
        if now - axis.last_reading < STALE:
            tilt += self._kp * axis.drift + self._kd * axis.speed
        return max(-self._max_tilt, min(self._max_tilt, tilt))


def main() -> None:
    parser = make_parser(__doc__, MAX_HOVER, 10.0)
    parser.add_argument("--kp", type=float, default=KP, help="deg per m of drift")
    parser.add_argument("--kd", type=float, default=KD, help="deg per m/s of drift speed")
    parser.add_argument("--max-tilt", type=float, default=MAX_TILT, help="deg added at most")
    args = parser.parse_args()
    check_args(parser, args)
    if not 0 < args.max_tilt <= 5:
        parser.error("--max-tilt must be above 0 and at most 5 degrees")
    if min(args.kp, args.kd) < 0:
        parser.error("--kp and --kd must not be negative")

    print(f"Gains: kp {args.kp}, kd {args.kd}, max tilt {args.max_tilt} deg")
    run(
        args,
        "hold",
        correct=lambda diagnosis, roll, pitch: WallHold(
            diagnosis, (roll, pitch), args.kp, args.kd, args.max_tilt
        ).correction,
        extra={"kp": args.kp, "kd": args.kd, "max_tilt": args.max_tilt, "version": 2},
        zero_time=ZERO_TIME,
    )


if __name__ == "__main__":
    main()
