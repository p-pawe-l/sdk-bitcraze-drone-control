"""A rectangular room in which Multi-ranger drones measure their position.

The room frame follows the Crazyflie's own convention. A drone stands facing +x, so x
grows forward along the room's length and y grows to the drone's left along its width.
The origin is the corner behind the drone and to its right. Every drone must stand
facing +x when it is prepared, which puts the whole swarm in this one frame.
Both sizes are in metres.
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Room:
    length: float
    width: float

    def __post_init__(self) -> None:
        if self.length <= 0 or self.width <= 0:
            raise ValueError("room length and width must be positive")
