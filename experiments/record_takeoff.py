"""Short hover that records the flight to CSV files, for calibration.

Flies like short_hover.py (it will drift, Ctrl+C cuts the motors), then asks where the
drone really landed. Writes to flights/:
  <time>.csv   every IMU packet of one flight, 100 per second
  summary.csv  one row per flight: trim, position from the IMU, measured position

uv run python experiments/record_takeoff.py radio://0/80/2M --hover 1 --roll -0.5

With --balance the drone is steered back to the takeoff point using the IMU only. The
IMU position drifts, so the drone may swing and slowly wander off.

--notch sets the firmware notch filter for the flight, as in imu_hold.py: rpm (the
default) follows the motors and runs only when the drone reports RPM (the flight says
whether it ran), static cuts --notch-freq, off switches both off. The settings before the
flight are put back after it, unless --keep-notch.
"""

import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from drift_diagnosis import append_csv
from imu_hold import add_notch_args, check_notch_args, notch_label, restore_notch, set_notch
from short_hover import MAX_HOVER, MAX_TRIM, MIN_BATTERY, MONITOR_VARIABLES, Monitor, fly

from sdk_bitcraze_drone_control.cflib_backend.ImuPosition import (
    CALIBRATION,
    IMU_VARIABLES,
    G,
    ImuPosition,
)

FLIGHTS = Path("flights")
AFTER = 10.0  # s, recorded after the motors stop
MAX_BALANCE_HOVER = 20.0  # s, with --balance or --regulator
MAX_CORRECTION = 2.0  # deg, the most --balance may add to the trim
POSITION_GAIN = 4.0  # deg per m
VELOCITY_GAIN = 6.0  # deg per m/s
MAX_DISTANCE = 1.0  # m, from the IMU; further than this lands
FLIGHT_HEIGHT = 0.5  # m
CUT_HEIGHT = 0.8  # m, more than this cuts the motors
# Trim of the drone with protocol 12; another drone needs its own.
DEFAULT_ROLL = -0.5  # deg, - pushes left
DEFAULT_PITCH = 0.4  # deg, + pushes back; against the steady drift forward
REGULATOR_GAIN = 4.0  # deg per m/s
DRAG = 0.3  # 1/s, a guess: how strongly the air brakes the drone
DRAG_FILTER = 0.5  # s, smooths out the vibrations
ZERO_TIME = 0.5  # s at the start of the hover, taken as "not moving"
COLUMNS = [
    "time",  # s since takeoff
    "drone_ms",
    "phase",
    "x",  # m forward, from the IMU
    "y",  # m left, from the IMU
    "still",
    *IMU_VARIABLES,
    "stateEstimate.z",
    "range.zrange",
    "pm.vbat",
    "command_roll",
    "command_pitch",
]
SUMMARY_COLUMNS = [
    "file",
    "uri",
    "protocol",
    "result",
    "hover",
    "roll",
    "pitch",
    "battery",
    "imu_x_cm",  # when the motors stop
    "imu_y_cm",
    "measured_x_cm",  # forward +, back -
    "measured_y_cm",  # left +, right -
    "note",
    "balance",
    "notch",
    "rpm_notches",  # filters running in the hover, on average; empty when not logged
]


class Recorder:
    """Feeds the IMU packets to ImuPosition and keeps them as CSV rows."""

    def __init__(self, imu: ImuPosition, monitor: Monitor, drag: DragRegulator) -> None:
        self.rows: list[list[object]] = []
        self._imu = imu
        self._monitor = monitor
        self._drag = drag
        self._phase = "takeoff"
        self._command = (0.0, 0.0)
        self._start: float | None = None
        self._notch: list[tuple[int, float]] = []  # in the hover: filters running, motor Hz

    def start(self) -> None:
        self._imu.reset()
        self._start = time.monotonic()

    def stop(self) -> None:
        self._phase = "stopped"

    def on_command(self, phase: str, roll: float, pitch: float) -> None:
        self._phase = phase
        self._command = (roll, pitch)

    def on_notch(self, _timestamp: int, data: dict[str, float], _config: object = None) -> None:
        if self._phase == "hover":
            speed = sum(data[f"imu_rpmf.f{i}"] for i in range(1, 5)) / 4
            self._notch.append((int(data["imu_rpmf.active"]), speed))

    def notch_report(self) -> float | None:
        """Prints whether the RPM notch ran in the hover; the filters running on average."""
        if not self._notch:
            print("RPM notch: no data from the hover")
            return None
        active = sum(n for n, _ in self._notch) / len(self._notch)
        if active > 0:
            speed = sum(hz for _, hz in self._notch) / len(self._notch)
            print(f"RPM notch: {active:.1f} filters running, motors at {speed:.0f} Hz")
        else:
            print(
                "RPM notch: never ran, the drone reports no RPM."
                " Use --notch static --notch-freq <Hz>"
            )
        return round(active, 1)

    def on_data(self, timestamp: int, data: dict[str, float], _config: object = None) -> None:
        self._imu.on_data(timestamp, data)
        if self._start is None:
            return
        elapsed = time.monotonic() - self._start
        self._drag.on_data(timestamp, data, self._phase)
        x, y = self._imu.xy()
        values = self._monitor.values
        self.rows.append(
            [round(elapsed, 3), timestamp, self._phase, round(x, 4), round(y, 4)]
            + [int(self._imu.still)]
            + [round(data[name], 5) for name in IMU_VARIABLES]
            + [values[name] for name in ("stateEstimate.z", "range.zrange", "pm.vbat")]
            + [round(angle, 3) for angle in self._command]
        )


class DragRegulator:
    """Tilts against the speed, which is guessed from how the air brakes the drone.

    In the air the accelerometer does not feel gravity sideways, only the air. Flying
    forward at a steady speed therefore shows as a small steady pull backwards.
    """

    def __init__(self) -> None:
        self.velocity = (0.0, 0.0)  # m/s forward and left
        self._filtered: list[float] | None = None
        self._zero: list[float] | None = None
        self._start: int | None = None

    def on_data(self, timestamp: int, data: dict[str, float], phase: str) -> None:
        if phase not in ("hover", "landing"):
            return
        raw = [data["acc.x"] * G, data["acc.y"] * G]
        if self._start is None or self._filtered is None:
            self._start, self._last = timestamp, timestamp
            self._filtered, self._sum, self._count = raw, [0.0, 0.0], 0
        step = min(1.0, (timestamp - self._last) / 1000 / DRAG_FILTER)
        self._last = timestamp
        self._filtered = [f + (a - f) * step for f, a in zip(self._filtered, raw, strict=True)]
        if self._zero is None:
            self._sum = [total + a for total, a in zip(self._sum, raw, strict=True)]
            self._count += 1
            if timestamp - self._start >= ZERO_TIME * 1000:
                self._zero = [total / self._count for total in self._sum]
                self._filtered = list(self._zero)
            return
        vx, vy = (-(f - zero) / DRAG for f, zero in zip(self._filtered, self._zero, strict=True))
        self.velocity = (vx, vy)

    def correction(self) -> tuple[float, float]:
        vx, vy = self.velocity
        return tuple(
            max(-MAX_CORRECTION, min(MAX_CORRECTION, REGULATOR_GAIN * v)) for v in (vy, vx)
        )


def correction(imu: ImuPosition) -> tuple[float, float]:
    """Roll and pitch, in degrees, that push the drone back to where it took off.

    Positive roll moves it right, positive pitch (nose up) moves it back.
    """
    x, y, vx, vy = imu.body_state()

    def limit(angle: float) -> float:
        return max(-MAX_CORRECTION, min(MAX_CORRECTION, angle))

    return (
        limit(POSITION_GAIN * y + VELOCITY_GAIN * vy),
        limit(POSITION_GAIN * x + VELOCITY_GAIN * vx),
    )


def print_angles(rows: list[list[object]]) -> None:
    """Shows whether the drone tilted the way it was told to."""
    hover = [row for row in rows if row[COLUMNS.index("phase")] == "hover"]
    if not hover:
        return
    for axis in ("roll", "pitch"):
        flown = [row[COLUMNS.index(f"stabilizer.{axis}")] for row in hover]
        told = [row[COLUMNS.index(f"command_{axis}")] for row in hover]
        print(f"{axis}: told {sum(told) / len(told):+.2f}, flew {sum(flown) / len(flown):+.2f} deg")


def save(path: Path, columns: list[str], rows: list[list[object]]) -> None:
    """Appends the rows, with a header when the file is new."""
    path.parent.mkdir(exist_ok=True)
    new = not path.exists()
    with path.open("a", newline="") as file:
        writer = csv.writer(file)
        if new:
            writer.writerow(columns)
        writer.writerows(rows)


def ask_cm(question: str) -> float | str:
    """Empty answer = not measured."""
    while True:
        answer = input(question).strip().replace(",", ".")
        try:
            return float(answer) if answer else ""
        except ValueError:
            print("Not a number")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("uri", nargs="?", default="radio://0/80/2M")
    parser.add_argument(
        "--hover",
        type=float,
        default=1.0,
        help="seconds, at most 3 (20 with --balance or --regulator)",
    )
    parser.add_argument("--roll", type=float, default=DEFAULT_ROLL, help="trim in degrees")
    parser.add_argument("--pitch", type=float, default=DEFAULT_PITCH, help="trim in degrees")
    parser.add_argument("--balance", action="store_true", help="steer back using the IMU")
    parser.add_argument("--regulator", action="store_true", help="steer using air drag")
    add_notch_args(parser)
    args = parser.parse_args()
    check_notch_args(parser, args)
    if args.balance and args.regulator:
        parser.error("use --balance or --regulator, not both")
    max_hover = MAX_BALANCE_HOVER if args.balance or args.regulator else MAX_HOVER
    if not 0 <= args.hover <= max_hover:
        parser.error(f"--hover must be 0 to {max_hover}")
    if not (abs(args.roll) <= MAX_TRIM and abs(args.pitch) <= MAX_TRIM):
        parser.error(f"--roll and --pitch must be within +-{MAX_TRIM} degrees")

    saved, rpm = set_notch(args.uri, args)
    notch = notch_label(args)
    print(f"Notch: {notch}")
    try:
        record(args, notch, rpm and args.notch in ("rpm", "both"))
    finally:
        if not args.keep_notch:
            restore_notch(args.uri, saved)


def record(args: argparse.Namespace, notch: str, watch_rpm: bool) -> None:
    """One recorded flight; watch_rpm logs whether the RPM notch runs."""
    name = datetime.now().strftime("%Y-%m-%d_%H-%M-%S") + ".csv"
    result = "landed"
    monitor = Monitor(CUT_HEIGHT)
    imu = ImuPosition()
    drag = DragRegulator()
    recorder = Recorder(imu, monitor, drag)

    cflib.crtp.init_drivers()
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache="./cache")) as scf:
        cf = scf.cf
        scf.wait_for_params()
        protocol = cf.platform.get_protocol_version()
        if int(cf.param.get_value("deck.bcZRanger2")) != 1:
            raise SystemExit("No Z-ranger detected")

        monitor_log = LogConfig(name="monitor", period_in_ms=50)
        for variable, kind in MONITOR_VARIABLES.items():
            monitor_log.add_variable(variable, kind)
        imu_log = LogConfig(name="imu", period_in_ms=10)
        for variable in IMU_VARIABLES:
            imu_log.add_variable(variable, "float")
        cf.log.add_config(monitor_log)
        cf.log.add_config(imu_log)
        notch_log = LogConfig(name="rpm_notch", period_in_ms=100)
        if watch_rpm:
            notch_log.add_variable("imu_rpmf.active", "uint8_t")
            for i in range(1, 5):
                notch_log.add_variable(f"imu_rpmf.f{i}", "float")  # Hz, 0 when unknown
            notch_log.data_received_cb.add_callback(recorder.on_notch)
            cf.log.add_config(notch_log)
        monitor_log.data_received_cb.add_callback(monitor.on_data)
        imu_log.data_received_cb.add_callback(recorder.on_data)

        print("Calibrating, do not move the drone...")
        monitor_log.start()
        imu_log.start()
        if watch_rpm:
            notch_log.start()
        try:
            if not imu.wait_calibrated(3 * CALIBRATION):
                raise SystemExit("No IMU data from the drone")
            monitor.check()
            battery = monitor.values["pm.vbat"]
            if battery < MIN_BATTERY:
                raise SystemExit(f"Battery too low: {battery:.2f} V")
            print(f"Trim: roll {args.roll:+.2f}, pitch {args.pitch:+.2f} deg")
            input(f"Battery {battery:.2f} V. Area clear? Enter = fly, Ctrl+C = cancel ")
            monitor.check()
            try:
                cf.supervisor.send_arming_request(True)
                time.sleep(1.0)
                recorder.start()
                try:
                    fly(
                        cf,
                        monitor,
                        args.hover,
                        args.roll,
                        args.pitch,
                        correct=(
                            drag.correction
                            if args.regulator
                            else (lambda: correction(imu)) if args.balance else None
                        ),
                        too_far=lambda: args.balance and math.hypot(*imu.xy()) > MAX_DISTANCE,
                        on_command=recorder.on_command,
                        target=FLIGHT_HEIGHT,
                    )
                finally:
                    recorder.stop()
                    x, y = imu.xy()
                time.sleep(AFTER)
            except KeyboardInterrupt:
                result = "aborted: Ctrl+C"
            except Exception as error:
                result = f"aborted: {error}"
            finally:
                cf.supervisor.send_arming_request(False)
        finally:
            if watch_rpm:
                notch_log.stop()
            imu_log.stop()
            monitor_log.stop()
            time.sleep(0.2)  # let the last packets leave before the link closes

    print(result)
    if not recorder.rows:
        raise SystemExit("Nothing recorded")
    save(FLIGHTS / name, COLUMNS, recorder.rows)
    print_angles(recorder.rows)
    print(f"Saved {len(recorder.rows)} rows to {FLIGHTS / name}")
    rpm_notches = recorder.notch_report() if watch_rpm else None

    measured_x: float | str = ""
    measured_y: float | str = ""
    note = ""
    try:
        print("Measure from the takeoff point, seen from behind the drone. Enter = skip")
        measured_x = ask_cm("cm forward (+) or back (-): ")
        measured_y = ask_cm("cm left (+) or right (-): ")
        note = input("Note: ")
    except KeyboardInterrupt, EOFError:
        print()
    row = [name, args.uri, protocol, result, args.hover, args.roll, args.pitch, round(battery, 2)]
    row += [round(x * 100, 1), round(y * 100, 1), measured_x, measured_y, note]
    row.append("regulator" if args.regulator else int(args.balance))
    row += [notch, "" if rpm_notches is None else rpm_notches]
    # merges the new columns into an older summary.csv
    append_csv(FLIGHTS / "summary.csv", SUMMARY_COLUMNS, [row], header=False)
    print(f"IMU says x={x * 100:+.0f} cm, y={y * 100:+.0f} cm")


if __name__ == "__main__":
    main()
