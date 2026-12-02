from typing import Protocol

from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo


class Scanner(Protocol):
    def scan(self) -> list[DroneInfo]: ...
