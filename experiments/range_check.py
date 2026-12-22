"""
test lab fly
"""

import argparse
import csv
import time
from datetime import datetime
from pathlib import Path
from typing import TextIO

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

FLIGHTS = Path("flights")
SIDES = ["front", "back", "left", "right", "up", "zrange"]
OUT_OF_RANGE = 4000  # mm, the deck reports more than this when it sees nothing


def show(_timestamp: int, data: dict[str, float], _config: object) -> None:
    cells = []
    for side in SIDES:
        mm = data[f"range.{side}"]
        cells.append(f"{side:>6} {'  -  ' if mm >= OUT_OF_RANGE else f'{mm / 1000:5.2f}'}")
    print("  ".join(cells) + " m", flush=True)


class CsvRecorder:
    """Writes each reading at once, so nothing is lost when the program is killed."""

    def __init__(self, file: TextIO) -> None:
        self._file = file
        self._writer = csv.writer(file)
        self._first: int | None = None  # drone ms
        self._write(["time_s", *(f"{side}_mm" for side in SIDES)])

    def on_data(self, timestamp: int, data: dict[str, float], _config: object) -> None:
        if self._first is None:
            self._first = timestamp
        seconds = (timestamp - self._first) / 1000
        self._write([seconds, *(data[f"range.{side}"] for side in SIDES)])

    def _write(self, row: list[object]) -> None:
        self._writer.writerow(row)
        self._file.flush()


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

        FLIGHTS.mkdir(exist_ok=True)
        path = FLIGHTS / f"ranges_{datetime.now():%Y-%m-%d_%H-%M-%S}.csv"
        with path.open("w", newline="") as file:
            recorder = CsvRecorder(file)
            config.data_received_cb.add_callback(recorder.on_data)
            print(f"Saving to {path}")
            config.start()
            try:
                while True:
                    time.sleep(0.5)
            except KeyboardInterrupt:
                pass
            finally:
                config.stop()
                config.data_received_cb.remove_callback(recorder.on_data)
        print(f"\nSaved to {path}")


if __name__ == "__main__":
    main()
