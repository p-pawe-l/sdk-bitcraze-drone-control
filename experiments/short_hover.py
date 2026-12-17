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
MAX_HEIGHT = 0.8  # m, more than this cuts the motors
MAX_DATA_AGE = 0.5  # s, older sensor data cuts the motors
MIN_BATTERY = 3.3  # V, before takeoff
LANDED_RANGE = 50  # mm, Z-ranger reading at which landing stops the motors
LANDED_HEIGHT = 0.12  # m, stateEstimate.z must agree, in case the Z-ranger glitches
LANDING_HEIGHT = 0.02  # m, the lowest height asked for
LANDING_TIMEOUT = 4.0  # s, then the motors stop anyway
MIN_FLIGHT_BATTERY = 3.2  # V, less than this in the air lands
MONITOR_VARIABLES = {
    "stabilizer.roll": "float",
    "stabilizer.pitch": "float",
    "stateEstimate.z": "float",
    "pm.vbat": "float",
    "range.zrange": "uint16_t",  # mm
}


class Monitor:
    """Latest sensor data; check() raises when the flight must be aborted."""

    def __init__(self, max_height: float = MAX_HEIGHT) -> None:
        self._max_height = max_height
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
        if self.values["stateEstimate.z"] > self._max_height:
            raise RuntimeError(f"too high: {self.values['stateEstimate.z']:.2f} m")

    def landed(self) -> bool:
        return (
            self.values["range.zrange"] <= LANDED_RANGE
            and self.values["stateEstimate.z"] <= LANDED_HEIGHT
        )


def fly(
    cf: Crazyflie,
    monitor: Monitor,
    hover: float,
    roll: float,
    pitch: float,
    correct: Callable[[], tuple[float, float]] | None = None,
    too_far: Callable[[], bool] = lambda: False,
    on_command: Callable[[str, float, float], None] = lambda phase, roll, pitch: None,
    target: float = HEIGHT,
) -> None:
    """Flies the whole profile. The motors are always cut at the end, whatever happens.

    `correct` returns degrees of roll and pitch added to the trim after takeoff.
    """

    ramp = RAMP_TIME * target / HEIGHT  # the same climb speed at every height

    def send(phase: str, height: float) -> None:
        monitor.check()
        r, p = roll, pitch
        if correct is not None and phase != "takeoff":
            extra_roll, extra_pitch = correct()
            r, p = r + extra_roll, p + extra_pitch
        on_command(phase, r, p)
        cf.commander.send_zdistance_setpoint(r, p, 0.0, height)
        time.sleep(PERIOD)

    try:
        start = time.monotonic()
        while (elapsed := time.monotonic() - start) < ramp:
            send("takeoff", max(target * elapsed / ramp, 0.05))
        while time.monotonic() - start < ramp + hover:
            if monitor.values["pm.vbat"] < MIN_FLIGHT_BATTERY or too_far():
                print("Landing early")
                break
            send("hover", target)
        landing = time.monotonic()
        while (elapsed := time.monotonic() - landing) < LANDING_TIMEOUT and not monitor.landed():
            send("landing", max(target * (1 - elapsed / ramp), LANDING_HEIGHT))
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
        for name, kind in MONITOR_VARIABLES.items():
            config.add_variable(name, kind)
        cf.log.add_config(config)
        config.data_received_cb.add_callback(monitor.on_data)
        config.start()
        try:
            time.sleep(3.0)
            monitor.check()
            battery = monitor.values["pm.vbat"]
            if battery < MIN_BATTERY:
                raise SystemExit(f"Battery too low: {battery:.2f} V")
            input(f"Battery {battery:.2f} V. Area clear? Enter = fly, Ctrl+C = cancel ")
            monitor.check()
            cf.supervisor.send_arming_request(True)
            try:
                time.sleep(3.0)
                fly(cf, monitor, args.hover, args.roll, args.pitch)
            finally:
                cf.supervisor.send_arming_request(False)
            print("Landed")
        finally:
            config.stop()
            time.sleep(0.2)  # let the last packets leave before the link closes


if __name__ == "__main__":
    main()
