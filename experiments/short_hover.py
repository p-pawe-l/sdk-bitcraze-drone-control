"""Short hover for a drone with only an IMU and a Z-ranger: up to 0.3 m, hover, land.

The drone holds its attitude and height, NOT its position: it will drift.
Ctrl+C cuts the motors at once (the drone falls).

uv run python experiments/short_hover.py radio://0/80/2M --roll 0.0 --pitch 0.0
"""

import argparse
import time
from collections.abc import Callable

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

HEIGHT = 0.3  # m
RAMP_TIME = 1.0  # s, both up and down
MAX_HOVER = 3.0  # s
PERIOD = 0.02  # s, between setpoints
MAX_TRIM = 3.0  # deg
MAX_TILT = 20.0  # deg, more than this cuts the motors
MAX_HEIGHT = 0.6  # m, more than this cuts the motors
MAX_DATA_AGE = 0.5  # s, older sensor data cuts the motors
MIN_BATTERY = 3.7  # V, before takeoff
LANDED_HEIGHT = 0.05  # m, height at which landing stops the motors


class Monitor:
    """Latest sensor data; check() raises when the flight must be aborted."""

    def __init__(self) -> None:
        self.values: dict[str, float] = {}
        self.received = 0.0

    def on_data(self, _timestamp: int, data: dict[str, float], _config: object) -> None:
        self.values = data
        self.received = time.monotonic()

    def check(self) -> None:
        if time.monotonic() - self.received > MAX_DATA_AGE:
            raise RuntimeError("sensor data stopped")
        tilt = max(abs(self.values["stabilizer.roll"]), abs(self.values["stabilizer.pitch"]))
        if tilt > MAX_TILT:
            raise RuntimeError(f"tilted {tilt:.0f} deg")
        if self.values["stateEstimate.z"] > MAX_HEIGHT:
            raise RuntimeError(f"too high: {self.values['stateEstimate.z']:.2f} m")


def fly(cf: Crazyflie, check: Callable[[], None], hover: float, roll: float, pitch: float) -> None:
    """Flies the whole profile. The motors are always cut at the end, whatever happens."""
    total = 2 * RAMP_TIME + hover
    try:
        start = time.monotonic()
        while (elapsed := time.monotonic() - start) < total:
            check()
            ramp = min(elapsed, total - elapsed) / RAMP_TIME
            height = max(HEIGHT * min(1.0, ramp), LANDED_HEIGHT)
            cf.commander.send_zdistance_setpoint(roll, pitch, 0.0, height)
            time.sleep(PERIOD)
    finally:
        cf.commander.send_stop_setpoint()
        cf.commander.send_notify_setpoint_stop()
        cf.supervisor.send_arming_request(False)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("uri", nargs="?", default="radio://0/80/2M")
    parser.add_argument("--hover", type=float, default=2.0, help="seconds, at most 3")
    parser.add_argument("--roll", type=float, default=0.0, help="trim in degrees")
    parser.add_argument("--pitch", type=float, default=0.0, help="trim in degrees")
    args = parser.parse_args()
    if not 0 <= args.hover <= MAX_HOVER:
        parser.error(f"--hover must be 0 to {MAX_HOVER}")
    if abs(args.roll) > MAX_TRIM or abs(args.pitch) > MAX_TRIM:
        parser.error(f"--roll and --pitch must be within +-{MAX_TRIM} degrees")

    cflib.crtp.init_drivers()
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache="./cache")) as scf:
        cf = scf.cf
        scf.wait_for_params()
        if int(cf.param.get_value("deck.bcZRanger2")) != 1:
            raise SystemExit("No Z-ranger detected")

        monitor = Monitor()
        config = LogConfig(name="hover", period_in_ms=50)
        for name in ("stabilizer.roll", "stabilizer.pitch", "stateEstimate.z", "pm.vbat"):
            config.add_variable(name, "float")
        cf.log.add_config(config)
        config.data_received_cb.add_callback(monitor.on_data)
        config.start()
        try:
            time.sleep(1.0)
            monitor.check()
            battery = monitor.values["pm.vbat"]
            if battery < MIN_BATTERY:
                raise SystemExit(f"Battery too low: {battery:.2f} V")
            input(f"Battery {battery:.2f} V. Area clear? Enter = fly, Ctrl+C = cancel ")
            monitor.check()
            cf.supervisor.send_arming_request(True)
            try:
                time.sleep(1.0)
                fly(cf, monitor.check, args.hover, args.roll, args.pitch)
            finally:
                cf.supervisor.send_arming_request(False)
            print("Landed")
        finally:
            config.stop()
            time.sleep(0.2)  # let the last packets leave before the link closes


if __name__ == "__main__":
    main()
