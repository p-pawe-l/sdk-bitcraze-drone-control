import json
import threading
from dataclasses import asdict, is_dataclass
from enum import Enum
from pathlib import Path
from typing import Any

from sdk_bitcraze_drone_control.flight_logging.FlightLogger import FlightLogger
from sdk_bitcraze_drone_control.flight_logging.formatting import timestamp


def _to_json(value: Any) -> Any:
    """Fallback for values json cannot serialize (positions, enums, ...)."""
    if is_dataclass(value) and not isinstance(value, type):
        return asdict(value)
    if isinstance(value, Enum):
        return value.name
    if hasattr(value, "__dict__"):
        return vars(value)
    return str(value)


class JsonFileLogger(FlightLogger):
    """Writes one JSON object per line (JSON Lines), easy to load for analysis."""

    def __init__(self, path: str):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = self.path.open("a", encoding="utf-8", buffering=1)
        self._lock = threading.Lock()  # drones log from their own threads

    def log(self, drone: str, event: str, data: dict) -> None:
        record = {"timestamp": timestamp(), "drone": drone, "event": event, "data": data}
        line = json.dumps(record, default=_to_json)
        with self._lock:
            if not self._file.closed:
                self._file.write(line + "\n")

    def close(self) -> None:
        with self._lock:
            self._file.close()
