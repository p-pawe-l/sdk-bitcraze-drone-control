from dataclasses import dataclass


@dataclass(frozen=True)
class Room:
    """A rectangular room the Multi-ranger measures the position in.

    Room frame: the origin is the corner behind and to the right of a drone facing +x;
    x runs along `length`, y (to the drone's left) along `width`. Every drone must stand
    facing +x when it is prepared, so all of them share this frame.
    """

    length: float  # m, along x
    width: float  # m, along y

    def __post_init__(self) -> None:
        if self.length <= 0 or self.width <= 0:
            raise ValueError("room length and width must be positive")
