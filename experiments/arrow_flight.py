"""Hover steered with the arrow keys: you see the drift and push against it.

  arrows  push the drone that way, seen from behind it (every press adds 0.2 degrees)
  space   land
  r       back to the trim the flight started with
  Ctrl+C  cut the motors at once, the drone falls

The motors are plotted live in a browser, at the address printed before the flight.
The trim is remembered for each drone in flights/trims.json.

uv run python experiments/arrow_flight.py radio://0/80/2M --hover 5
"""

import argparse
import contextlib
import json
import os
import select
import sys
import termios
import time
import tty
from collections.abc import Iterator
from pathlib import Path

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from motor_plot import MotorPlot
from short_hover import MAX_TRIM, MIN_BATTERY, MONITOR_VARIABLES, Monitor, fly

TRIMS = Path("flights/trims.json")
HEIGHT = 0.5  # m
CUT_HEIGHT = 0.8  # m, more than this cuts the motors
MAX_HOVER = 20.0  # s
KEY_STEP = 0.2  # deg per press
KEY_PERIOD = 0.1  # s, a held key counts at most this often
ARROWS = {  # (roll, pitch): positive roll pushes right, positive pitch pushes back
    "A": (0, -1),  # up
    "B": (0, 1),  # down
    "C": (1, 0),  # right
    "D": (-1, 0),  # left
}


class Pilot:
    """The trim, changed by the keys."""

    def __init__(self, roll: float, pitch: float) -> None:
        self.start = (roll, pitch)
        self.roll, self.pitch = roll, pitch
        self.land = False
        self.history: list[tuple[float, float]] = []  # in the hover
        self._last_key = 0.0
        self._pending = ""

    def feed(self, text: str) -> None:
        text = self._pending + text
        self._pending = ""
        while text:
            if text[0] == "\x1b":
                if len(text) < 3 and text in ("\x1b", "\x1b[", "\x1bO"):
                    self._pending = text  # the rest of the arrow has not come yet
                    return
                if text[1:2] in ("[", "O"):
                    self._push(text[2])
                    text = text[3:]
                    continue
            elif text[0] == " ":
                self.land = True
            elif text[0] == "r":
                self.roll, self.pitch = self.start
            text = text[1:]

    def _push(self, arrow: str) -> None:
        now = time.monotonic()
        if arrow not in ARROWS or now - self._last_key < KEY_PERIOD:
            return
        self._last_key = now
        roll, pitch = ARROWS[arrow]
        self.roll = max(-MAX_TRIM, min(MAX_TRIM, self.roll + roll * KEY_STEP))
        self.pitch = max(-MAX_TRIM, min(MAX_TRIM, self.pitch + pitch * KEY_STEP))
        print(f"roll {self.roll:+.1f}  pitch {self.pitch:+.1f}")

    def on_command(self, phase: str, _roll: float, _pitch: float) -> None:
        while select.select([sys.stdin], [], [], 0)[0]:
            data = os.read(sys.stdin.fileno(), 64)
            if not data:  # the terminal is gone
                self.land = True
                return
            self.feed(data.decode(errors="ignore"))
        if phase == "hover":
            self.history.append((self.roll, self.pitch))

    def average(self) -> tuple[float, float] | None:
        """Mean trim in the second half of the hover; the last press alone may be braking."""
        half = self.history[len(self.history) // 2 :]
        if not half:
            return None
        return tuple(round(sum(values) / len(half), 2) for values in zip(*half, strict=True))


@contextlib.contextmanager
def single_keys() -> Iterator[None]:
    """Keys arrive at once and unechoed; Ctrl+C still interrupts."""
    saved = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin)
        termios.tcflush(sys.stdin, termios.TCIFLUSH)
        yield
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSAFLUSH, saved)


def load_trims() -> dict[str, list[float]]:
    return json.loads(TRIMS.read_text()) if TRIMS.exists() else {}


def start_motor_plot(cf: Crazyflie) -> LogConfig | None:
    """The plot is only a view: when it fails, the flight goes on without it."""
    try:
        plot = MotorPlot()
        config = plot.log_config()
        cf.log.add_config(config)
        config.start()
        print(f"Motor plot: {plot.start()}")
        return config
    except (KeyError, AttributeError, OSError) as error:
        print(f"No motor plot: {error}")
        return None


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("uri", nargs="?", default="radio://0/80/2M")
    parser.add_argument("--hover", type=float, default=5.0, help="seconds, at most 20")
    parser.add_argument("--roll", type=float, help="degrees, instead of the remembered trim")
    parser.add_argument("--pitch", type=float, help="degrees, instead of the remembered trim")
    args = parser.parse_args()
    if not 0 <= args.hover <= MAX_HOVER:
        parser.error(f"--hover must be 0 to {MAX_HOVER}")
    if not all(abs(angle) <= MAX_TRIM for angle in (args.roll or 0.0, args.pitch or 0.0)):
        parser.error(f"--roll and --pitch must be within +-{MAX_TRIM} degrees")
    if not sys.stdin.isatty():
        raise SystemExit("Run it in a terminal, the arrow keys are needed")

    trims = load_trims()
    result = "Landed"
    cflib.crtp.init_drivers()
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache="./cache")) as scf:
        cf = scf.cf
        scf.wait_for_params()
        if int(cf.param.get_value("deck.bcZRanger2")) != 1:
            raise SystemExit("No Z-ranger detected")
        # every chip has its own number, so the drones are told apart on one channel
        drone = "-".join(f"{int(cf.param.get_value(f'cpu.id{i}')):08x}" for i in range(3))
        roll, pitch = trims.get(drone, [0.0, 0.0])
        roll = roll if args.roll is None else args.roll
        pitch = pitch if args.pitch is None else args.pitch
        pilot = Pilot(roll, pitch)

        monitor = Monitor(CUT_HEIGHT)
        config = LogConfig(name="monitor", period_in_ms=50)
        for name, kind in MONITOR_VARIABLES.items():
            config.add_variable(name, kind)
        cf.log.add_config(config)
        config.data_received_cb.add_callback(monitor.on_data)
        config.start()
        motors = start_motor_plot(cf)
        try:
            time.sleep(1.0)
            monitor.check()
            battery = monitor.values["pm.vbat"]
            if battery < MIN_BATTERY:
                raise SystemExit(f"Battery too low: {battery:.2f} V")
            known = "remembered" if drone in trims else "new drone"
            print(f"Drone {drone} ({known}), trim: roll {roll:+.2f}, pitch {pitch:+.2f}")
            print("Open the plot first, then click back into this terminal")
            print("Arrows = push, space = land, r = reset, Ctrl+C = CUT MOTORS")
            input(f"Battery {battery:.2f} V. Area clear? Enter = fly, Ctrl+C = cancel ")
            monitor.check()
            try:
                with single_keys():
                    cf.supervisor.send_arming_request(True)
                    time.sleep(1.0)
                    fly(
                        cf,
                        monitor,
                        args.hover,
                        roll,
                        pitch,
                        correct=lambda: (pilot.roll - roll, pilot.pitch - pitch),
                        too_far=lambda: pilot.land,
                        on_command=pilot.on_command,
                        target=HEIGHT,
                    )
            except KeyboardInterrupt:
                result = "Aborted: Ctrl+C"
            except Exception as error:
                result = f"Aborted: {error}"
            finally:
                cf.supervisor.send_arming_request(False)
        finally:
            config.stop()
            if motors is not None:
                motors.stop()
            time.sleep(0.2)  # let the last packets leave before the link closes

    print(result)
    average = pilot.average()
    if average is None:
        return
    print(f"Mean trim in the second half: roll {average[0]:+.2f}, pitch {average[1]:+.2f}")
    if input("Remember it for this drone? [y/N] ").strip().lower() in ("y", "t"):
        trims[drone] = list(average)
        TRIMS.parent.mkdir(exist_ok=True)
        TRIMS.write_text(json.dumps(trims, indent=2) + "\n")
        print(f"Saved to {TRIMS}")


if __name__ == "__main__":
    main()
