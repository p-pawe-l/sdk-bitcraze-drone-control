from enum import Enum


class FlightState(Enum):
    IDLE = 1
    READY = 2
    FLYING = 3
    LANDED = 4
    ERROR = 5
