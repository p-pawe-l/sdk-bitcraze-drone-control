import threading
from pathlib import Path

from sdk_bitcraze_drone_control.flight_logging.FlightLogger import FlightLogger
from sdk_bitcraze_drone_control.flight_logging.formatting import format_event


class TextFileLogger(FlightLogger):
    def __init__(self, path: str):
        self._path = Path(path)
        self._path.parent.mkdir(parents=True, exist_ok=True)
        # Append, so several runs end up in one file; line buffering keeps the
        # file readable while the program is still running.
        self._file = self._path.open("a", encoding="utf-8", buffering=1)
        self._lock = threading.Lock()  # drones log from their own threads

    def log(self, drone: str, event: str, data: dict) -> None:
        with self._lock:
            if not self._file.closed:
                self._file.write(format_event(drone, event, data) + "\n")

    def close(self) -> None:
        with self._lock:
            self._file.close()
