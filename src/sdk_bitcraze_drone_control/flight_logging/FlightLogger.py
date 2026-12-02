from typing import Protocol


class FlightLogger(Protocol):
    def log(self, drone: str, event: str, data: dict) -> None: ...

    def close(self) -> None: ...
