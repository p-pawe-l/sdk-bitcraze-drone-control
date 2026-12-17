"""Hover held by the Lighthouse: take off, hold one point, land.

The drone itself holds the position: its Kalman estimator joins the Lighthouse angles
with the IMU, and its own position controller flies to the point this script sets
(the high-level commander). Nothing is steered from this computer, so the radio's delay
does not matter. The script only watches, and lands or cuts the motors when it must.

The point is above where the drone stands, unless --x and --y say otherwise (room
coordinates, as calibrated in cfclient). The live plot shows the drone from above
with the circle it should stay in.

It lands when the base stations are lost, the drone leaves the cage around the point,
climbs too high or the battery is low. A tilt over 25 degrees or stale data cuts the
motors. Ctrl+C cuts the motors at once (the drone falls).

Writes flights/lighthouse_<time>.csv and a row to flights/lighthouse_summary.csv.

uv run python experiments/lighthouse_hover.py radio://0/80/2M --hover 15
"""

import argparse
import math
import statistics
import time
from collections.abc import Callable
from datetime import datetime
from pathlib import Path

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.supervisor import Supervisor
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from drift_diagnosis import append_csv
from position_plot import (
    COLUMNS,
    RADIUS,
    PositionPlot,
    has_log,
    has_param,
    reset_estimator,
    start_logs,
)

FLIGHTS = Path("flights")
HEIGHT = 0.5  # m
MAX_HEIGHT = 1.5  # m, the most --height may ask for
MAX_HOVER = 60.0  # s
CLIMB_SPEED = 0.25  # m/s, for takeoff and landing
MOVE_TIME = 2.0  # s, to fly to the point when it is not right above the drone
CAGE = 0.8  # m in x and y around the point; outside it lands
OVERSHOOT = 0.4  # m above the asked height lands
MIN_BATTERY = 3.4  # V, before takeoff
MIN_FLIGHT_BATTERY = 3.2  # V, less than this in the air lands
MAX_TILT = 50.0  # deg, more than this cuts the motors
MAX_DATA_AGE = 0.5  # s, older position data cuts the motors
LOST_TIME = 0.5  # s without base stations lands
LANDED_HEIGHT = 0.05  # m, the motors stop below this when landing
SETTLE_TIMEOUT = 10.0  # s for the estimator to find the position
PERIOD = 0.02  # s, of the watching loop
TAKEOFF_CHECK = 0.15  # m: lower than this after the climb, the drone did not take off

SUMMARY_COLUMNS = [
    "file",
    "uri",
    "drone",
    "result",
    "hover",
    "height",
    "target_x",
    "target_y",
    "battery",
    "inside",  # share of the hover within --radius
    "rms_cm",  # distance from the point in x and y
    "max_cm",
    "mean_dx_cm",  # a steady offset of the whole hover
    "mean_dy_cm",
    "z_rms_cm",  # height error
    "stations_min",
    "note",
]


class Abort(Exception):
    """The motors must be cut now."""


class Flight:
    """Sends the high-level commands and checks the drone before every step."""

    def __init__(self, cf: Crazyflie, plot: PositionPlot, target: tuple[float, float, float]):
        self.cf = cf
        self.plot = plot
        self.target = target
        self.floor = 0.0  # m, the z the drone reads standing on the floor
        self.land_reason = ""
        self.landing = False
        self._lost_since: float | None = None

    def watch(
        self, seconds: float, until: Callable[[dict[str, float]], bool] = lambda _data: False
    ) -> None:
        """Checks the drone for `seconds`; stops early when `until` or a landing reason."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            data = self.check()
            if until(data) or (self.land_reason and not self.landing):
                return
            time.sleep(PERIOD)

    def check(self) -> dict[str, float]:
        data, age, status = self.plot.latest()
        if not data or age > MAX_DATA_AGE:
            raise Abort("position data stopped")
        tilt = max(abs(data["stabilizer.roll"]), abs(data["stabilizer.pitch"]))
        if tilt > MAX_TILT:
            raise Abort(f"tilted {tilt:.0f} deg")
        if self.landing:
            return data
        x, y, z = (data[f"stateEstimate.{axis}"] for axis in "xyz")
        tx, ty, tz = self.target
        active = status.get("lighthouse.bsActive")
        now = time.monotonic()
        if active is not None and int(active) == 0:
            self._lost_since = self._lost_since or now
            if now - self._lost_since > LOST_TIME:
                self.land_reason = "base stations lost"
        else:
            self._lost_since = None
        if max(abs(x - tx), abs(y - ty)) > CAGE:
            self.land_reason = f"left the {CAGE} m cage"
        if z > tz + OVERSHOOT:
            self.land_reason = f"too high: {z:.2f} m"
        if status.get("pm.vbat", 99.0) < MIN_FLIGHT_BATTERY:
            self.land_reason = "battery low"
        return data

    def fly(self, hover: float) -> None:
        hl = self.cf.high_level_commander
        tx, ty, tz = self.target
        data = self.check()
        yaw = math.radians(data["stabilizer.yaw"])  # keep the heading it has

        self.plot.set_phase("takeoff")
        climb = max((tz - self.floor) / CLIMB_SPEED, 1.0)
        hl.takeoff(tz, climb, yaw=None)  # straight up from where it stands
        self.watch(climb + 0.5)
        data, _, _ = self.plot.latest()
        if not self.land_reason and data["stateEstimate.z"] < self.floor + TAKEOFF_CHECK:
            self.land_reason = "did not take off (motors not running?)"
        if not self.land_reason:
            hl.go_to(tx, ty, tz, yaw, MOVE_TIME)
            self.watch(MOVE_TIME)
        if not self.land_reason:
            self.hold(hover)
        self.land()

    def hold(self, hover: float) -> None:
        """The hover itself; a subclass may do its work here, calling watch() or check()."""
        self.plot.set_phase("hover")
        self.watch(hover)

    def land(self) -> None:
        self.landing = True
        self.plot.set_phase("landing")
        data, _, _ = self.plot.latest()
        z = data.get("stateEstimate.z", self.target[2])
        duration = max((z - self.floor) / CLIMB_SPEED, 1.0)
        self.cf.high_level_commander.land(self.floor, duration, yaw=None)
        landed = self.floor + LANDED_HEIGHT
        self.watch(duration + 2.0, until=lambda d: d["stateEstimate.z"] < landed)

    def cut(self) -> None:
        self.cf.high_level_commander.stop()
        self.cf.commander.send_stop_setpoint()
        self.cf.supervisor.send_arming_request(False)


# bits of the supervisor state, as cflib's Supervisor names them
CAN_BE_ARMED, IS_ARMED, IS_TUMBLED, IS_LOCKED = 0, 1, 5, 6


def supervisor_bits(cf: Crazyflie) -> int | None:
    """The supervisor state; None when this firmware cannot tell."""
    if cf.platform.get_protocol_version() >= 12:
        return cf.supervisor.read_bitfield()
    # older firmware: no supervisor port, but often the same bits as a log variable
    if not has_log(cf, "supervisor.info"):
        return None
    got: list[int] = []
    config = LogConfig(name="supervisor", period_in_ms=100)
    config.add_variable("supervisor.info", "uint16_t")
    config.data_received_cb.add_callback(lambda _t, data, _c: got.append(data["supervisor.info"]))
    cf.log.add_config(config)
    config.start()
    end = time.monotonic() + 1.0
    while not got and time.monotonic() < end:
        time.sleep(0.05)
    config.stop()
    config.delete()
    return int(got[-1]) if got else None


def supervisor_state(bits: int) -> str:
    return ", ".join(cf_name for i, cf_name in enumerate(Supervisor.STATES) if bits >> i & 1)


def check_supervisor(cf: Crazyflie) -> None:
    """Refuses to fly when the firmware would ignore the commands anyway."""
    bits = supervisor_bits(cf)
    if bits is None:
        print("This firmware does not report its state: not checked")
        return
    if bits >> IS_LOCKED & 1:
        raise SystemExit(
            "The drone is locked (after a crash or an emergency stop) and ignores every"
            " command: switch it off and on, then run again"
        )
    if bits >> IS_TUMBLED & 1:
        raise SystemExit("The drone is upside down or tilted: put it flat on the floor")
    if not bits >> CAN_BE_ARMED & 1:
        raise SystemExit(f"The drone cannot be armed now ({supervisor_state(bits) or 'no state'})")


def check_armed(cf: Crazyflie) -> None:
    bits = supervisor_bits(cf)
    if bits is not None and not bits >> IS_ARMED & 1:
        raise Abort(f"the drone did not arm ({supervisor_state(bits) or 'no state'})")


def summarize(rows: list[list[object]], radius: float) -> dict[str, object]:
    col = {name: COLUMNS.index(name) for name in COLUMNS}
    hover = [row for row in rows if row[1] == "hover" and row[col["error_cm"]] is not None]
    if not hover:
        print("No hover recorded")
        return {}
    errors = [row[col["error_cm"]] for row in hover]
    dx = [(row[col["x"]] - row[col["target_x"]]) * 100 for row in hover]
    dy = [(row[col["y"]] - row[col["target_y"]]) * 100 for row in hover]
    dz = [(row[col["z"]] - row[col["target_z"]]) * 100 for row in hover]
    stations = [row[col["stations"]] for row in hover if row[col["stations"]] is not None]
    inside = sum(e <= radius * 100 for e in errors) / len(errors)
    result = {
        "inside": round(inside, 3),
        "rms_cm": round(math.sqrt(statistics.fmean(e * e for e in errors)), 2),
        "max_cm": round(max(errors), 2),
        "mean_dx_cm": round(statistics.fmean(dx), 2),
        "mean_dy_cm": round(statistics.fmean(dy), 2),
        "z_rms_cm": round(math.sqrt(statistics.fmean(v * v for v in dz)), 2),
        "stations_min": min(stations) if stations else "",
    }
    seconds = hover[-1][0] - hover[0][0]
    print(f"\nHover, {seconds:.1f} s:")
    print(f"  inside {radius * 100:g} cm: {inside * 100:.0f} % of the time")
    print(f"  distance from the point: RMS {result['rms_cm']} cm, max {result['max_cm']} cm")
    print(f"  steady offset: x {result['mean_dx_cm']:+} cm, y {result['mean_dy_cm']:+} cm")
    print(f"  height error: RMS {result['z_rms_cm']} cm")
    if stations:
        print(f"  base stations seen: at least {min(stations)}")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("uri", nargs="?", default="radio://0/80/2M/E7E7E7E7E7")
    parser.add_argument("--hover", type=float, default=15.0, help=f"seconds, at most {MAX_HOVER}")
    parser.add_argument("--height", type=float, default=HEIGHT, help="m above the floor")
    parser.add_argument("--x", type=float, help="m, room x of the point (default: here)")
    parser.add_argument("--y", type=float, help="m, room y of the point (default: here)")
    parser.add_argument("--radius", type=float, default=RADIUS, help="m, the circle to stay in")
    parser.add_argument(
        "--any-floor",
        action="store_true",
        help="fly even when the drone does not read z 0 on the floor; heights count from there",
    )
    args = parser.parse_args()
    if not 0 <= args.hover <= MAX_HOVER:
        parser.error(f"--hover must be 0 to {MAX_HOVER}")
    if not 0.2 <= args.height <= MAX_HEIGHT:
        parser.error(f"--height must be 0.2 to {MAX_HEIGHT} m")
    if (args.x is None) != (args.y is None):
        parser.error("give both --x and --y, or neither")

    name = "lighthouse_" + datetime.now().strftime("%Y-%m-%d_%H-%M-%S") + ".csv"
    result = "landed"
    plot = PositionPlot(args.radius, CAGE)
    target: tuple[float, float, float] = (0.0, 0.0, args.height)
    battery = 0.0

    cflib.crtp.init_drivers()
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache="./cache")) as scf:
        cf = scf.cf
        scf.wait_for_params()
        if (
            not has_param(cf, "deck.bcLighthouse4")
            or int(cf.param.get_value("deck.bcLighthouse4")) != 1
        ):
            raise SystemExit("No Lighthouse deck detected")
        drone = "-".join(f"{int(cf.param.get_value(f'cpu.id{i}')):08x}" for i in range(3))
        cf.param.set_value("stabilizer.estimator", "2")  # Kalman
        if has_param(cf, "commander.enHighLevel"):  # on by default in newer firmware
            cf.param.set_value("commander.enHighLevel", "1")

        configs = start_logs(cf, plot)
        print(f"Live plot: {plot.start()}")
        flight = Flight(cf, plot, target)
        try:
            time.sleep(1.0)
            _, _, status = plot.latest()
            if (active := status.get("lighthouse.bsActive")) is not None:
                print(f"Base stations seen: {bin(int(active)).count('1')}")
            print("Keep the drone still while the estimator settles...")
            if not reset_estimator(cf, plot, SETTLE_TIMEOUT):
                raise SystemExit(f"The position did not settle within {SETTLE_TIMEOUT:.0f} s")
            data, _, status = plot.latest()
            x, y, z = (data[f"stateEstimate.{axis}"] for axis in "xyz")
            print(f"Drone at x {x:+.3f}, y {y:+.3f}, z {z:+.3f} m")
            floor = 0.0
            if abs(z) > 0.15:
                if not args.any_floor:
                    raise SystemExit(
                        f"The drone says it is {z:.2f} m high: is the geometry right?"
                        " (--any-floor flies anyway, from this height)"
                    )
                floor = z
                print(f"Warning: the floor is taken as z {z:+.2f} m; the geometry is off")
            tx = x if args.x is None else args.x
            ty = y if args.y is None else args.y
            if max(abs(tx - x), abs(ty - y)) > CAGE - 0.1:
                raise SystemExit(f"The point is more than {CAGE - 0.1:.1f} m away: start nearer")
            target = (tx, ty, floor + args.height)
            flight.target = target
            flight.floor = floor
            plot.set_target(target)
            battery = status.get("pm.vbat", 0.0)
            if battery < MIN_BATTERY:
                raise SystemExit(f"Battery too low: {battery:.2f} V")
            check_supervisor(cf)
            print(f"Point: x {tx:+.3f}, y {ty:+.3f}, height {args.height:.2f} m")
            input(f"Battery {battery:.2f} V. Area clear? Enter = fly, Ctrl+C = cancel ")
            flight.check()
            try:
                cf.supervisor.send_arming_request(True)
                time.sleep(1.0)
                check_armed(cf)
                flight.fly(args.hover)
                if flight.land_reason:
                    result = f"landed early: {flight.land_reason}"
            except KeyboardInterrupt:
                result = "aborted: Ctrl+C"
            except Exception as error:  # Abort included
                result = f"aborted: {error}"
            finally:
                flight.cut()
                plot.set_phase("stopped")
            time.sleep(1.0)
        finally:
            for config in configs:
                config.stop()
            time.sleep(0.2)  # let the last packets leave before the link closes

    print(result.capitalize())
    rows = list(plot.all_rows)
    if not rows:
        raise SystemExit("Nothing recorded")
    append_csv(FLIGHTS / name, COLUMNS, rows, header=True)
    print(f"Saved {len(rows)} rows to {FLIGHTS / name}")
    summary = summarize(rows, args.radius)
    try:
        note = input("Note (Enter = none; the plot stays open until then): ")
    except KeyboardInterrupt, EOFError:
        note = ""
        print()
    summary |= {
        "file": name,
        "uri": args.uri,
        "drone": drone,
        "result": result,
        "hover": args.hover,
        "height": args.height,
        "target_x": round(target[0], 3),
        "target_y": round(target[1], 3),
        "battery": round(battery, 2),
        "note": note,
    }
    row = [summary.get(column, "") for column in SUMMARY_COLUMNS]
    append_csv(FLIGHTS / "lighthouse_summary.csv", SUMMARY_COLUMNS, [row], header=False)


if __name__ == "__main__":
    main()
