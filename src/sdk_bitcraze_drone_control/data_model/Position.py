from dataclasses import dataclass
from math import dist


@dataclass
class Position:
    x: float
    y: float
    z: float

    def distance_to(self, other: Position) -> float:
        return dist((self.x, self.y, self.z), (other.x, other.y, other.z))
