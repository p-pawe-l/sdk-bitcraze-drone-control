"""Hover that holds its place with the IMU alone: no walls, no Lighthouse.

What the IMU tells about the sideways motion:
  - the tilt: 1 degree accelerates the drone by about 0.17 m/s^2 (the recorded flights
    showed it). Integrated, that is the speed, but a small error in the angle that counts
    as level grows into a large speed within seconds.
  - the accelerometer's x and y: in flight the thrust has no sideways part, so what they
    measure sideways is the air the drone moves against (rotor drag), about -mu * speed.
    That does not drift, but it is small (0.1 m/s is about 2.5 mg) and noisy.
An observer joins both: the tilt for the quick changes, the drag for the slow speed. It
also learns the steady pull the tilt alone misses, as wall_hold.py does with the walls.

The regulator works on the thrust vector. From the position and speed the IMU estimates
(from where the drone took off) it asks for one sideways acceleration, a vector that
points back against the drift:
  a = -kp' * position - kd' * speed      (forward and left together, m/s^2)
The thrust is then tilted so that its sideways part gives that acceleration and also
cancels the learned pull: tan(tilt) = (pull - a) / g on each axis, the height being kept
by the firmware. What this adds to the trim is limited to --max-tilt as a whole vector,
so a drift on the diagonal tilts no more than one along an axis, and the direction is
kept when the limit cuts it. --kp and --kd stay in degrees per m and per m/s (what a
small tilt gives: kp' = g * kp in radians), so the tuning of wall_hold.py still holds.
Steering starts with the hover; the estimate already runs from the lift-off.

The drag model: the air brakes the drone by mu * r * speed, where
  - mu is set apart for forward and left (--mu-forward, --mu-left; --mu sets both): the
    drone with its decks is not round;
  - r is how fast the rotors spin against the reference just after the lift-off (from
    the RPM when the drone reports it, else from the motor power): the rotor drag grows
    with the rotor speed. --no-drag-thrust keeps r at 1;
  - mu is also fitted in the air, without walls: the drag the accelerometer measures
    follows the tilt like a first-order filter, df/dt = mu * r * (g tan(tilt) - pull - f),
    so how fast it follows tells mu. A steady error in the accelerometer or in the level
    adds only a constant there, so it does not spoil the fit. The fit needs the drone to
    tilt back and forth a little, which the regulator does. With --mu-online the fitted
    value is used while it is clear enough (FIT_MIN_WINDOWS, FIT_MIN_CORR), the mu set
    before the flight otherwise. The motor noise in the accelerometer decides how clear
    the fit gets: the notch helps it most.

The takeoff: the accelerometer reading just after the lift-off is taken as no speed, but
the rotors spinning up unevenly (a weak motor) tilt the drone before anything steers it,
and that tilt has already given it a speed then. So the speed the tilt away from the trim
gave since the lift-off is counted in the reference (--no-takeoff-speed: not).

What it cannot do: the drag is measured against the accelerometer reading just after the
lift-off (it is never exactly 0), so an error in that reading, or the accelerometer
changing during the flight, is a speed the drone keeps. It slows the drift; it cannot
remove it.

The Multi-ranger, when it is on, only watches: the plot shows the drift the walls see
next to the IMU estimate, and after the flight the drag (mu) is fitted from the walls.
Without walls in range only the end of the hover stops a drift: fly low, in open space.

The firmware's notch filter can cut the motor vibration out of the gyro and the
accelerometer before the estimate sees them (--notch, needs the firmware with imu_notch
and imu_rpmf). rpm (the default) follows each motor's speed and its harmonics, but works
only when the drone reports RPM; the summary says whether it ran. static cuts one fixed
--notch-freq. off switches both off, to compare. The settings before the flight are put
back after it.

First flight, near walls, to measure the drag (the regulator only cancels the pull):
uv run python experiments/imu_hold.py radio://0/80/2M --hover 10 --pitch 0.7 --roll -1.1 --kp 0 --kd 0
then fly with the fitted value: ... --mu <fitted>
Ctrl+C cuts the motors at once (the drone falls).
"""

import argparse
import math
import threading
import time
from collections import deque
from collections.abc import Callable

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from drift_diagnosis import COLUMNS, PAGE, Diagnosis, check_args, fit, make_parser, run
from motor_plot import POWER, RPM
from short_hover import Monitor

MAX_HOVER = 20.0  # s
G = 9.81  # m/s^2
KP = 6.0  # deg per m, as in wall_hold.py
KD = 14.0  # deg per m/s
MAX_TILT = 3.0  # deg, the most the correction may add to the trim, pull included
# 1/s, drag acceleration per speed. A guess for a Crazyflie with two decks, from the
# published rotor drag; fit it with a flight near walls and pass --mu.
MU = 0.25
BLEND = 1.0  # s: slower changes of speed come from the drag, quicker ones from the tilt
ACC_FILTER = 0.1  # s, low-pass on the accelerometer
ACC_PERIOD_MS = 20
MAX_PULL = 3.0  # deg, the most pull the observer may learn
MAX_STEP = 0.1  # s, a longer gap between accelerometer packets is not integrated over
# s: the walls' speed is fitted over 0.4 s and arrives about 0.15 s late, so it tells
# the speed of about this long ago
WALL_LAG = 0.35
# m/s: a faster estimate is wrong (the flights of 15:40 believed 3-7 m/s and steered
# the drone into obstacles); the axis then keeps only the trim
MAX_SPEED = 0.3
LIFTOFF = 0.03  # m: higher, the drone has left the ground
SETTLE = 0.2  # s after the lift-off: the filter forgets the ground
REFERENCE_TIME = 0.3  # s after that: the accelerometer reading taken as no speed
NOTCH_PERIOD_MS = 100
MU_RANGE = (0.05, 2.0)  # 1/s, what --mu and the fit may be
ROTOR_RATIO = (0.5, 2.0)  # the most the rotor speed may scale the drag
FIT_WINDOW = 1.0  # s per point of the drag fit
FIT_SKIP = 1.0  # s at the start of the fit: its filters settle after the lift-off
FIT_MIN_WINDOWS = 8  # points before --mu-online trusts the fit
FIT_MIN_CORR = 0.6  # and how well they must lie on a line
NOTCH_PARAMS = ["imu_notch.enable", "imu_notch.freq", "imu_notch.q"]
RPM_NOTCH_PARAMS = ["imu_rpmf.enable", "imu_rpmf.harmonics", "imu_rpmf.q"]
IMU_COLUMNS = [
    "imu_forward_cm",  # where the IMU thinks the drone is, from the start of the hover
    "imu_left_cm",
    "imu_speed_forward_cm_s",
    "imu_speed_left_cm_s",
    "acc_forward_mg",  # the accelerometer, filtered
    "acc_left_mg",
]
FIRST = len(COLUMNS)  # index of the first IMU column in a row

# The drift chart shows the IMU estimate (dashed) next to the walls (solid).
_CHART = "{series:[{n:'forward +',i:10},{n:'left +',i:11}],sym:true,span:5}"
_IMU_CHART = (
    "{series:[{n:'forward, walls',i:10},{n:'left, walls',i:11},"
    f"{{n:'forward, IMU',i:{FIRST},dash:1,c:1}},{{n:'left, IMU',i:{FIRST + 1},dash:1,c:2}}],"
    "sym:true,span:5}"
)
_TEXT = "<p>Measured from the walls. Shaded: the hover.</p>"
_IMU_TEXT = (
    "<p>Solid: measured from the walls (when in range). Dashed: what the IMU estimates and"
    " the regulator steers by. Shaded: the hover.</p>"
)
for _old in (_CHART, _TEXT, "<h1>Drift diagnosis</h1>"):
    assert PAGE.count(_old) == 1, _old
IMU_PAGE = (
    PAGE.replace(_CHART, _IMU_CHART)
    .replace(_TEXT, _IMU_TEXT)
    .replace("<h1>Drift diagnosis</h1>", "<h1>IMU hold</h1>")
    .replace("<title>Drift</title>", "<title>IMU hold</title>")
)


def tilt_accel(tilt: float) -> float:
    """m/s^2 sideways from a thrust tilted `tilt` degrees, at constant height."""
    return G * math.tan(math.radians(tilt))


def accel_tilt(accel: float) -> float:
    """Degrees of tilt whose thrust gives `accel` m/s^2 sideways, at constant height."""
    return math.degrees(math.atan(accel / G))


def thrust_vector(
    axes: tuple[Axis, Axis],
    trim: tuple[float, float],
    gains: tuple[float, float, float],
    point: tuple[tuple[float, float, float], ...] = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
) -> tuple[float, float]:
    """Roll and pitch (degrees) added to the trim (roll, pitch) by the regulator.

    axes are forward and left; gains are kp (deg/m), kd (deg/(m/s)) and the most tilt
    the result may have as a vector. point is, forward and left, where the drone should
    be: position (m), speed (m/s) and acceleration (m/s^2); the default holds the place
    of the lift-off. An axis whose speed estimate has run away asks for nothing (it
    keeps the trim)."""
    kp, kd = (G * math.radians(k) for k in gains[:2])  # m/s^2 per m, per m/s
    most = gains[2]
    wanted: list[float] = []
    for axis, axis_trim, (position, speed, ahead) in zip(
        axes, (trim[1], trim[0]), point, strict=True
    ):  # pitch, roll
        if abs(axis.speed) > MAX_SPEED:
            wanted.append(0.0)
            continue
        # m/s^2 back against the drift away from the point, plus the point's own
        accel = -kp * (axis.position - position) - kd * (axis.speed - speed) + ahead
        # a positive tilt pushes towards negative position: -tilt_accel(tilt) + pull = accel
        wanted.append(accel_tilt(axis.pull - accel) - axis_trim)
    pitch, roll = wanted
    size = math.hypot(roll, pitch)
    if size > most:  # shorter, same direction
        roll, pitch = roll * most / size, pitch * most / size
    return roll, pitch


class DragFit:
    """mu on one axis, from how the drag force follows the tilt.

    The drag force f (the accelerometer) obeys df/dt = mu * r * (g tan(tilt) - f) + c,
    with c constant (the pull, the reference). Over each FIT_WINDOW: Y = change of f,
    X = integral of r * (g tan(tilt) - f), both divided by the window's length (it varies
    by a packet, and c grows with it); the slope of Y against X is mu.
    """

    def __init__(self) -> None:
        self.points: list[tuple[float, float]] = []  # (X, Y)
        self._f0: float | None = None
        self._tilt: float | None = None  # filtered like the force, so both lag alike
        self._x = 0.0
        self._t = 0.0
        self._skip = FIT_SKIP

    def add(self, step: float, tilt: float, force: float, ratio: float) -> bool:
        """True when a window has just ended. `force` is the filtered accelerometer."""
        if self._tilt is None:
            self._tilt = tilt
        else:
            self._tilt += step / (ACC_FILTER + step) * (tilt - self._tilt)
        if self._skip > 0:
            self._skip -= step
            return False
        if self._f0 is None:
            self._f0 = force
            return False
        self._x += ratio * (tilt_accel(self._tilt) - force) * step
        self._t += step
        if self._t < FIT_WINDOW:
            return False
        self.points.append((self._x / self._t, (force - self._f0) / self._t))
        self._f0, self._x, self._t = force, 0.0, 0.0
        return True

    def estimate(self) -> tuple[float, float, int] | None:
        """(mu, correlation, points), or None while there is too little to tell."""
        n = len(self.points)
        if n < 5:
            return None
        mx = sum(x for x, _ in self.points) / n
        my = sum(y for _, y in self.points) / n
        sxx = sum((x - mx) ** 2 for x, _ in self.points)
        syy = sum((y - my) ** 2 for _, y in self.points)
        sxy = sum((x - mx) * (y - my) for x, y in self.points)
        if not sxx or not syy:
            return None
        return sxy / sxx, sxy / math.sqrt(sxx * syy), n

    def trusted(self) -> float | None:
        """The fitted mu once it is clear enough to fly with."""
        found = self.estimate()
        if found is None:
            return None
        mu, corr, n = found
        if n < FIT_MIN_WINDOWS or corr < FIT_MIN_CORR or not MU_RANGE[0] <= mu <= MU_RANGE[1]:
            return None
        return mu


class Axis:
    """Speed, position and steady pull on one axis, from the tilt and the drag."""

    def __init__(self, trim: float, reference: float, mu: float, blend: float) -> None:
        self.position = 0.0  # m
        self.speed = 0.0  # m/s
        # m/s^2, what pushes the drone when it is level; at first: what the trim cancels
        self.pull = G * math.radians(trim)
        self._reference = reference  # m/s^2, the reading taken as "not moving"
        self.mu = mu  # 1/s at the reference rotor speed
        omega = 1 / blend
        self._gain_speed, self._gain_pull = 2 * omega, omega * omega  # critically damped

    def update(self, step: float, tilt: float, force: float, ratio: float = 1.0) -> None:
        """`tilt` in degrees, positive pushes towards negative position; `force` is the
        accelerometer on this axis, m/s^2; `ratio` the rotor speed against the reference."""
        mu = self.mu * ratio
        drag_speed = -(force - self._reference) / mu
        error = drag_speed - self.speed
        accel = -tilt_accel(tilt) + self.pull - mu * self.speed
        self.speed += (accel + self._gain_speed * error) * step
        most = G * math.radians(MAX_PULL)
        self.pull = max(-most, min(most, self.pull + self._gain_pull * error * step))
        self.position += self.speed * step

    def relative(self, force: float) -> float:
        return force - self._reference

    def pull_tilt(self) -> float:
        """Degrees of tilt that cancel the pull."""
        return math.degrees(self.pull / G)


class ImuHold(Diagnosis):
    """The Diagnosis of drift_diagnosis.py plus the IMU regulator.

    cflib's thread calls on_acc 50 times a second and updates the estimate; fly() calls
    correction() before every setpoint and gets the latest tilt.
    """

    page = IMU_PAGE
    columns = COLUMNS + IMU_COLUMNS

    def __init__(
        self,
        monitor: Monitor,
        max_range: float,
        zero_time: float,
        gains: tuple[float, float, float],
        mu: tuple[float, float],
        blend: float,
        rpm_log: bool = False,
        drag_thrust: bool = True,
        mu_online: bool = False,
        takeoff_speed: bool = True,
    ) -> None:
        super().__init__(monitor, max_range, zero_time)
        self._rpm_log = rpm_log  # the firmware has the RPM notch: log what it does
        self._notch: list[tuple[int, float]] = []  # in the hover: filters running, motor Hz
        self._kp, self._kd, self._max_tilt = gains
        self._mu, self._blend = mu, blend  # mu: forward, left
        self._drag_thrust, self._mu_online = drag_thrust, mu_online
        self._rotor: tuple[float, str] | None = None  # latest rotor speed and what it is from
        self._rotor_ref: float | None = None  # at the reference, just after the lift-off
        self._fits = (DragFit(), DragFit())
        self._mu_switched: list[str] = []  # when --mu-online took a fitted value
        self._takeoff_speed = takeoff_speed
        self._kick: tuple[float, float] | None = None  # m/s the takeoff gave, at the reference
        self._imu_lock = threading.Lock()  # never take Diagnosis's lock while holding it
        self._trim = (0.0, 0.0)  # roll, pitch
        self._force: tuple[float, float] | None = None  # filtered, forward and left, m/s^2
        self._forces: deque[tuple[float, float, float]] = deque(maxlen=100)  # monotonic s
        self._last: float | None = None  # drone s of the last accelerometer packet
        self._hover_since: float | None = None  # monotonic s
        self._liftoff: float | None = None  # monotonic s
        # (step, pitch, roll, force, rotor) from the lift-off until the reference is known
        self._start: list[tuple[float, float, float, tuple[float, float], float | None]] = []
        self._offset: tuple[float, float] | None = None  # IMU position when the walls start
        self._axes: tuple[Axis, Axis] | None = None  # forward, left
        # where to steer, forward and left: position, speed, accel; set under _imu_lock
        self._point: tuple[tuple[float, float, float], ...] = ((0.0, 0.0, 0.0),) * 2
        self._output = (0.0, 0.0)
        self._wall_readings = 0
        self._pairs: tuple[list[tuple[float, float]], ...] = ([], [])  # (speed, force)

    def extra_configs(self) -> list[LogConfig]:
        config = LogConfig(name="acc", period_in_ms=ACC_PERIOD_MS)
        for name in ("acc.x", "acc.y"):  # g, x forward, y left
            config.add_variable(name, "float")
        config.data_received_cb.add_callback(self.on_acc)
        if not self._rpm_log:
            return [config]
        notch = LogConfig(name="rpm_notch", period_in_ms=NOTCH_PERIOD_MS)
        notch.add_variable("imu_rpmf.active", "uint8_t")
        for i in range(1, 5):
            notch.add_variable(f"imu_rpmf.f{i}", "float")  # Hz, 0 when unknown
        notch.data_received_cb.add_callback(self.on_notch)
        return [config, notch]

    def on_notch(self, _timestamp: int, data: dict[str, float], _config: object = None) -> None:
        speeds = [data[f"imu_rpmf.f{i}"] for i in range(1, 5)]
        with self._imu_lock:
            if self._hover_since is not None:
                self._notch.append((int(data["imu_rpmf.active"]), sum(speeds) / 4))

    def on_data(self, timestamp: int, data: dict[str, float], _config: object = None) -> None:
        """Motor packets: the plot's row, and the rotor speed for the drag."""
        super().on_data(timestamp, data, _config)
        rpm = [data[name] for name in RPM]
        if all(rpm):
            rotor = (sum(rpm) / 4, "RPM")
        else:  # no RPM from this drone: the power, about as fast as it makes them spin
            rotor = (sum(data[name] for name in POWER) / 4, "power")
        with self._imu_lock:
            self._rotor = rotor

    def _takeoff_speeds(self, pitch_trim: float, roll_trim: float) -> list[tuple[float, float]]:
        """Speed (m/s, forward and left) after each packet since the lift-off, from the tilt
        away from the trim alone: the trim is taken as what holds the drone still."""
        v = [0.0, 0.0]
        speeds = []
        for step, pitch, roll, _force, _rotor in self._start:
            for k, (tilt, trim) in enumerate(((pitch, pitch_trim), (roll, roll_trim))):
                v[k] += (-tilt_accel(tilt) + tilt_accel(trim)) * step
            speeds.append((v[0], v[1]))
        return speeds

    def _ratio(self, rotor: float | None) -> float:
        """Rotor speed against the reference; 1 without the data or with --no-drag-thrust."""
        if not self._drag_thrust or rotor is None or not self._rotor_ref:
            return 1.0
        return max(ROTOR_RATIO[0], min(ROTOR_RATIO[1], rotor / self._rotor_ref))

    def regulator(self, roll: float, pitch: float):  # noqa: ANN201 - for run()
        with self._imu_lock:
            self._trim = (roll, pitch)
        return self.correction

    def correction(self) -> tuple[float, float]:
        """Roll and pitch added to the trim, in degrees. The first call starts the hold."""
        with self._imu_lock:
            if self._hover_since is None:
                self._hover_since = time.monotonic()
            return self._output

    def on_acc(self, timestamp: int, data: dict[str, float], _config: object = None) -> None:
        readings, _, _ = self.reading()
        walls = self.state()  # outside the IMU lock: it takes Diagnosis's lock
        now = time.monotonic()
        roll, pitch = self.angles()
        with self._imu_lock:
            rotor = None if self._rotor is None else self._rotor[0]
            seconds = timestamp / 1000
            step = 0.0 if self._last is None else min(seconds - self._last, MAX_STEP)
            self._last = seconds
            raw = (data["acc.x"] * G, data["acc.y"] * G)
            if self._force is None:
                self._force = raw
            else:
                share = step / (ACC_FILTER + step)
                self._force = (
                    self._force[0] + share * (raw[0] - self._force[0]),
                    self._force[1] + share * (raw[1] - self._force[1]),
                )
            self._forces.append((now, *self._force))
            if self._axes is None:
                if self._liftoff is None:
                    if self._monitor.values.get("stateEstimate.z", 0.0) < LIFTOFF:
                        return
                    self._liftoff = now
                self._start.append((step, pitch, roll, self._force, rotor))
                if now - self._liftoff < SETTLE + REFERENCE_TIME:
                    return
                # What the accelerometer reads just off the ground counts as no speed, less
                # the speed the takeoff already gave: a tilt away from the trim while the
                # rotors spin up (a weak motor) kicks the drone before anything steers it.
                # Then catch up on what happened since.
                skip = int(SETTLE * 1000 / ACC_PERIOD_MS)
                window = self._start[skip:]
                roll_trim, pitch_trim = self._trim
                speeds = self._takeoff_speeds(pitch_trim, roll_trim)[skip:]
                kick = [sum(v[k] for v in speeds) / len(speeds) for k in (0, 1)]
                if not self._takeoff_speed:
                    kick = [0.0, 0.0]
                self._kick = (kick[0], kick[1])
                # the drag force is -mu * speed: at the reference it already was -mu * kick
                reference = [
                    sum(w[3][k] for w in window) / len(window) + self._mu[k] * kick[k]
                    for k in (0, 1)
                ]
                rotors = [w[4] for w in window if w[4] is not None]
                self._rotor_ref = sum(rotors) / len(rotors) if rotors else None
                self._axes = (
                    Axis(pitch_trim, reference[0], self._mu[0], self._blend),
                    Axis(roll_trim, reference[1], self._mu[1], self._blend),
                )
                for past_step, past_pitch, past_roll, past_force, past_rotor in self._start[1:]:
                    ratio = self._ratio(past_rotor)
                    self._axes[0].update(past_step, past_pitch, past_force[0], ratio)
                    self._axes[1].update(past_step, past_roll, past_force[1], ratio)
                return
            forward, left = self._axes
            ratio = self._ratio(rotor)
            forward.update(step, pitch, self._force[0], ratio)
            left.update(step, roll, self._force[1], ratio)
            for k, (name, axis, tilt, force) in enumerate(
                (("forward", forward, pitch, self._force[0]), ("left", left, roll, self._force[1]))
            ):
                if self._fits[k].add(step, tilt, force, ratio) and self._mu_online:
                    # the fit while it is clear, else back to the mu set before the flight
                    fitted = self._fits[k].trusted()
                    target = self._mu[k] if fitted is None else fitted
                    if abs(target - axis.mu) > 0.01:
                        what = "set" if fitted is None else f"{fitted:.2f}"
                        self._mu_switched.append(f"{name} {what} at {now - self._liftoff:.1f} s")
                        axis.mu = target
            if self._hover_since is None:
                return  # taking off: estimate, but fly() only steers from the hover on
            if self._offset is None and now - self._hover_since >= self._zero_time / 2:
                self._offset = (forward.position, left.position)  # where the walls start
            self._output = thrust_vector(
                (forward, left), self._trim, (self._kp, self._kd, self._max_tilt), self._point
            )
            if readings != self._wall_readings:  # a new wall reading: pair it for the fit
                self._wall_readings = readings
                then = [f for f in self._forces if f[0] <= now - WALL_LAG]
                if then:
                    for k, axis in enumerate(self._axes):
                        speed = walls[k][1]
                        if speed is not None:
                            self._pairs[k].append((speed, axis.relative(then[-1][1 + k])))

    def _extra_values(self) -> list[object]:
        with self._imu_lock:
            force = self._force
            axes = self._axes
            offset = self._offset
        acc = [None, None] if force is None else [round(f / G * 1000, 2) for f in force]
        if axes is None:
            return [None, None, None, None, *acc]
        # from where the walls measure (the start of the hover), to compare the two
        start = offset or (0.0, 0.0)
        return [
            *(round((axis.position - o) * 100, 1) for axis, o in zip(axes, start, strict=True)),
            *(round(axis.speed * 100, 1) for axis in axes),
            *acc,
        ]

    def report(self) -> dict[str, object]:
        result: dict[str, object] = {}
        hover = [row for row in self.all_rows if row[1] == "hover"]
        print("IMU estimate against the walls:")
        for k, axis in enumerate(("forward", "left")):
            both = [
                (row[10 + k], row[FIRST + k])
                for row in hover
                if None not in (row[10 + k], row[FIRST + k])
            ]
            if both:
                rms = math.sqrt(sum((w - i) ** 2 for w, i in both) / len(both))
                print(
                    f"  {axis:7} position: walls {both[-1][0]:+.1f} cm, IMU {both[-1][1]:+.1f} cm at the end, differ by {rms:.1f} cm RMS"
                )
                result[f"imu_error_{axis}_cm"] = round(rms, 1)
            pairs = self._pairs[k]
            slope = fit(pairs)
            if slope is None or len(pairs) < 20:
                print(f"  {axis:7} drag: too few wall readings to fit")
                continue
            n = len(pairs)
            ms, mf = sum(p[0] for p in pairs) / n, sum(p[1] for p in pairs) / n
            sxy = sum((s - ms) * (f - mf) for s, f in pairs)
            sxx = sum((s - ms) ** 2 for s, _ in pairs)
            syy = sum((f - mf) ** 2 for _, f in pairs)
            corr = sxy / math.sqrt(sxx * syy) if sxx and syy else 0.0
            print(f"  {axis:7} drag: mu {-slope:.2f} 1/s, correlation {corr:+.2f} ({n} readings)")
            result[f"mu_{axis}"] = round(-slope, 3)
            result[f"mu_corr_{axis}"] = round(corr, 2)
        for k, axis in enumerate(("forward", "left")):
            acc = [row[FIRST + 4 + k] for row in hover if row[FIRST + 4 + k] is not None]
            if len(acc) > 10:
                mean = sum(acc) / len(acc)
                noise = math.sqrt(sum((a - mean) ** 2 for a in acc) / len(acc))
                # what that noise means for the speed: it limits what the drag can tell
                print(f"  {axis:7} accelerometer in the hover: {noise:.1f} mg spread")
                result[f"acc_noise_{axis}_mg"] = round(noise, 2)
        with self._imu_lock:
            fits = [fit_.estimate() for fit_ in self._fits]
            used = None if self._axes is None else [axis.mu for axis in self._axes]
            rotor, switched = self._rotor, list(self._mu_switched)
        with self._imu_lock:
            kick = self._kick
        if kick is not None:
            print(
                f"Takeoff kick (tilt away from the trim): forward {kick[0] * 100:+.1f},"
                f" left {kick[1] * 100:+.1f} cm/s"
                + ("" if self._takeoff_speed else " (not used: --no-takeoff-speed)")
            )
            result["kick_forward_cm_s"] = round(kick[0] * 100, 1)
            result["kick_left_cm_s"] = round(kick[1] * 100, 1)
        print("Drag fitted in the air, from how the accelerometer follows the tilt:")
        for k, axis in enumerate(("forward", "left")):
            if fits[k] is None:
                print(f"  {axis:7} too little tilting to tell")
                continue
            mu, corr, n = fits[k]
            clear = n >= FIT_MIN_WINDOWS and corr >= FIT_MIN_CORR
            print(
                f"  {axis:7} mu {mu:.2f} 1/s, correlation {corr:+.2f} ({n} windows)"
                + ("" if clear else ", not clear yet")
            )
            result[f"mu_fit_{axis}"] = round(mu, 3)
            result[f"mu_fit_corr_{axis}"] = round(corr, 2)
            if used is not None:
                result[f"mu_used_{axis}"] = round(used[k], 3)
        if switched:
            print(f"  --mu-online changed mu: {', '.join(switched)}")
        if self._drag_thrust and rotor is not None and self._rotor_ref:
            print(f"  drag scaled by the rotor speed, from the {rotor[1]}")
            result["drag_thrust_from"] = rotor[1]
        with self._imu_lock:
            notch = list(self._notch)
        if notch:
            active = sum(n for n, _ in notch) / len(notch)
            result["rpm_notches"] = round(active, 1)
            if active > 0:
                motor_hz = sum(hz for _, hz in notch) / len(notch)
                result["motor_hz"] = round(motor_hz, 1)
                print(f"  RPM notch: {active:.1f} filters running, motors at {motor_hz:.0f} Hz")
            else:
                print(
                    "  RPM notch: never ran, the drone reports no RPM (or it is off)."
                    " Use --notch static --notch-freq <Hz>"
                )
        if any(f"mu_corr_{a}" in result for a in ("forward", "left")):
            print(
                "  A correlation near -1 means the accelerometer sees the speed: use that mu."
                " Near 0: too little motion or too much noise."
            )
        return result


def set_notch(uri: str, args: argparse.Namespace) -> tuple[dict[str, str], bool]:
    """Sets the firmware notch for the flight; returns the values to put back and
    whether the firmware has the RPM notch."""
    cflib.crtp.init_drivers()
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache="./cache")) as scf:
        cf = scf.cf
        scf.wait_for_params()
        has = {
            n: cf.param.toc.get_element_by_complete_name(n) is not None
            for n in NOTCH_PARAMS + RPM_NOTCH_PARAMS
        }
        rpm = has["imu_rpmf.enable"]
        if args.notch != "off" and not has["imu_notch.enable"]:
            raise SystemExit(
                "This firmware has no notch filter: flash the one from crazyflie-firmware"
            )
        if args.notch == "rpm" and not rpm:
            raise SystemExit(
                "This firmware has no RPM notch (needs bidirectional DSHOT): use --notch static"
            )
        saved = {n: cf.param.get_value(n) for n, ok in has.items() if ok}
        wanted = {"imu_notch.enable": "0", "imu_rpmf.enable": "0"}
        if args.notch in ("rpm", "both"):
            wanted |= {"imu_rpmf.enable": "1", "imu_rpmf.harmonics": str(args.harmonics)}
            if args.rpm_q is not None:
                wanted["imu_rpmf.q"] = f"{args.rpm_q:.2f}"
        if args.notch in ("static", "both"):
            wanted |= {
                "imu_notch.enable": "1",
                "imu_notch.freq": f"{args.notch_freq:.1f}",
                "imu_notch.q": f"{args.notch_q:.2f}",
            }
        for name, value in wanted.items():
            if has.get(name):
                cf.param.set_value(name, value)
        time.sleep(0.3)  # let the last ones arrive before the link closes
    return saved, rpm


def restore_notch(uri: str, saved: dict[str, str]) -> None:
    if not saved:
        return
    try:
        with SyncCrazyflie(uri, cf=Crazyflie(rw_cache="./cache")) as scf:
            scf.wait_for_params()
            for name, value in saved.items():
                scf.cf.param.set_value(name, value)
            time.sleep(0.3)
        print("Notch settings put back as before the flight")
    except Exception as error:  # the drone may be off after a crash
        print(f"Could not put the notch settings back ({error}); a restart does")


def add_notch_args(parser: argparse.ArgumentParser) -> None:
    """The --notch options; record_takeoff.py uses them too."""
    parser.add_argument(
        "--notch",
        choices=["rpm", "static", "both", "off"],
        default="rpm",
        help="firmware notch on the IMU: follow the motors' RPM, a fixed frequency, both, none",
    )
    parser.add_argument("--notch-freq", type=float, help="Hz, for --notch static or both")
    parser.add_argument("--notch-q", type=float, default=3.0, help="static notch, width = freq / q")
    parser.add_argument("--harmonics", type=int, default=2, help="RPM notch, 1-3 per motor")
    parser.add_argument("--rpm-q", type=float, help="RPM notch q (default: the firmware's, 5)")
    parser.add_argument(
        "--keep-notch", action="store_true", help="do not put the old settings back"
    )


def check_notch_args(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    if args.notch in ("static", "both") and not (args.notch_freq and 0 < args.notch_freq < 500):
        parser.error("--notch static needs --notch-freq, 0 to 500 Hz")
    if not 0.5 <= args.notch_q <= 20 or not 1 <= args.harmonics <= 3:
        parser.error("--notch-q must be 0.5 to 20 and --harmonics 1 to 3")
    if args.rpm_q is not None and not 0.5 <= args.rpm_q <= 20:
        parser.error("--rpm-q must be 0.5 to 20")


def notch_label(args: argparse.Namespace) -> str:
    return args.notch + (f" {args.notch_freq:g} Hz q {args.notch_q:g}" if args.notch_freq else "")


def main() -> None:
    parser = make_parser(__doc__, MAX_HOVER, 10.0)
    add_hold_args(parser)
    args = parser.parse_args()
    check_args(parser, args)
    check_hold_args(parser, args)
    saved, rpm = set_notch(args.uri, args)
    notch = notch_label(args)
    print(f"Notch: {notch}")
    try:
        fly_hold(args, notch, rpm)
    finally:
        if not args.keep_notch:
            restore_notch(args.uri, saved)


def add_hold_args(parser: argparse.ArgumentParser) -> None:
    """The regulator's, the drag model's and the notch's arguments."""
    parser.add_argument("--kp", type=float, default=KP, help="deg per m of estimated drift")
    parser.add_argument("--kd", type=float, default=KD, help="deg per m/s of estimated speed")
    parser.add_argument("--max-tilt", type=float, default=MAX_TILT, help="deg added at most")
    parser.add_argument("--mu", type=float, default=MU, help="1/s, drag per speed, both axes")
    parser.add_argument("--mu-forward", type=float, help="1/s, instead of --mu forward")
    parser.add_argument("--mu-left", type=float, help="1/s, instead of --mu left")
    parser.add_argument(
        "--drag-thrust",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="scale the drag with the rotor speed",
    )
    parser.add_argument(
        "--mu-online", action="store_true", help="fly with the mu fitted in the air once clear"
    )
    parser.add_argument(
        "--takeoff-speed",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="count the speed the takeoff tilt gave in the reference",
    )
    parser.add_argument("--blend", type=float, default=BLEND, help="s, drag vs tilt")
    add_notch_args(parser)


def check_hold_args(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    """Checks what add_hold_args() added, sets args.mu_axes and prints the gains."""
    check_notch_args(parser, args)
    if not 0 < args.max_tilt <= 5:
        parser.error("--max-tilt must be above 0 and at most 5 degrees")
    if min(args.kp, args.kd) < 0:
        parser.error("--kp and --kd must not be negative")
    mu = (
        args.mu if args.mu_forward is None else args.mu_forward,
        args.mu if args.mu_left is None else args.mu_left,
    )
    if not all(MU_RANGE[0] <= m <= MU_RANGE[1] for m in (args.mu, *mu)):
        parser.error(f"--mu, --mu-forward and --mu-left must be {MU_RANGE[0]} to {MU_RANGE[1]}")
    args.mu_axes = mu
    if not 0.1 <= args.blend <= 10:
        parser.error("--blend must be 0.1 to 10 s")

    print(
        f"Gains: kp {args.kp}, kd {args.kd}, max tilt {args.max_tilt} deg,"
        f" mu forward {mu[0]}, left {mu[1]}"
        + (", scaled by the rotor speed" if args.drag_thrust else "")
        + (", fitted in the air" if args.mu_online else "")
    )


def fly_hold(
    args: argparse.Namespace,
    notch: str,
    rpm: bool,
    prefix: str = "imu",
    hold: Callable[..., ImuHold] | None = None,
    extra: dict[str, object] | None = None,
) -> None:
    """One flight; `hold` builds the ImuHold (by default ImuHold itself), `extra` adds to
    the summary."""
    hold = hold or ImuHold
    run(
        args,
        prefix,
        correct=lambda diagnosis, roll, pitch: diagnosis.regulator(roll, pitch),
        extra={
            "kp": args.kp,
            "kd": args.kd,
            "max_tilt": args.max_tilt,
            "mu": args.mu,
            "mu_set_forward": args.mu_axes[0],
            "mu_set_left": args.mu_axes[1],
            "drag_thrust": int(args.drag_thrust),
            "mu_online": int(args.mu_online),
            "takeoff_speed": int(args.takeoff_speed),
            "blend": args.blend,
            "notch": notch,
            **(extra or {}),
        },
        make=lambda monitor, max_range, zero_time: hold(
            monitor,
            max_range,
            zero_time,
            (args.kp, args.kd, args.max_tilt),
            args.mu_axes,
            args.blend,
            rpm_log=rpm and args.notch in ("rpm", "both"),
            drag_thrust=args.drag_thrust,
            mu_online=args.mu_online,
            takeoff_speed=args.takeoff_speed,
        ),
        need_walls=False,
    )


if __name__ == "__main__":
    main()
