"""Prints the Multi-ranger and Z-ranger readings live; the motors stay off.

To check a sensor: hold the drone in the air, move a hand towards each side from about
1 m to 5 cm and watch that side follow it. A side stuck at a few mm sees something
right in front of it (a cable, the battery, the strap, the protective film).

uv run python experiments/range_check.py radio://0/80/2M
Ctrl+C stops.
"""

import argparse
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

SIDES = ["front", "back", "left", "right", "up", "zrange"]
OUT_OF_RANGE = 4000  # mm, the deck reports more than this when it sees nothing


def show(_timestamp: int, data: dict[str, float], _config: object) -> None:
    cells = []
    for side in SIDES:
        mm = data[f"range.{side}"]
        cells.append(f"{side:>6} {'  -  ' if mm >= OUT_OF_RANGE else f'{mm / 1000:5.2f}'}")
    print("  ".join(cells) + " m", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("uri", nargs="?", default="radio://0/80/2M")
    args = parser.parse_args()

    cflib.crtp.init_drivers()
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache="./cache")) as scf:
        cf = scf.cf
        scf.wait_for_params()
        for deck in ("bcMultiranger", "bcZRanger2"):
            print(f"{deck}: {'yes' if int(cf.param.get_value(f'deck.{deck}')) else 'NO'}")
        config = LogConfig(name="ranges", period_in_ms=200)
        for side in SIDES:
            config.add_variable(f"range.{side}", "uint16_t")
        config.data_received_cb.add_callback(show)
        cf.log.add_config(config)
        config.start()
        try:
            while True:
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass
        finally:
            config.stop()


if __name__ == "__main__":
    main()
