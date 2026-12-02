from pathlib import Path

from sdk_bitcraze_drone_control.flight_logging.FlightLogger import FlightLogger


class JsonFileLogger(FlightLogger):
    def __init__(self, path: str):
        self.path = Path(path)

    def log(self, drone: str, event: str, data: dict) -> None: ...

    def close(self) -> None: ...
