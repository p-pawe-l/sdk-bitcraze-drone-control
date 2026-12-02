import sys
import threading
from typing import TextIO

from sdk_bitcraze_drone_control.flight_logging.FlightLogger import FlightLogger
from sdk_bitcraze_drone_control.flight_logging.formatting import format_event


class ConsoleLogger(FlightLogger):
    def __init__(self, stream: TextIO | None = None):
        # Resolved lazily so that a replaced sys.stdout (e.g. in tests) is respected.
        self._stream = stream
        self._lock = threading.Lock()  # drones log from their own threads

    def log(self, drone: str, event: str, data: dict) -> None:
        stream = self._stream or sys.stdout
        with self._lock:
            print(format_event(drone, event, data), file=stream, flush=True)

    def close(self) -> None:
        (self._stream or sys.stdout).flush()
