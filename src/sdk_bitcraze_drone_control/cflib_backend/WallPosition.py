from sdk_bitcraze_drone_control.cflib_backend.Room import Room

SIDES = ("front", "back", "left", "right")
MAX_RANGE = 3.0  # m, a longer reading counts as "no wall" found
JUMP = 0.25  # m between two readings of one side: a single such reading is taken as noise
AGREE = 0.10  # m, how far the walls on both sides of an axis may disagree
SENSOR_OFFSET = 0.0  # m from the drone's centre to a Multi-ranger sensor; not measured yet


def metres(data: dict[str, float], side: str) -> float | None:
    """Distance to the wall."""
    value = data[f"range.{side}"] / 1000
    return value if 0 < value <= MAX_RANGE else None


class WallPosition:
    """x, y in the room frame (see Room) from the Multi-ranger's distances to the walls."""

    def __init__(self, room: Room) -> None:
        self._room: Room = room
        self._walls: dict[str, float | None] = dict.fromkeys(SIDES)  # after the jump filter
        self._last_raw: dict[str, float | None] = dict.fromkeys(SIDES)
        self._position: tuple[float, float] | None = None

    def get_room(self) -> Room:
        return self._room

    def start_position(self, readings: list[dict[str, float]]) -> tuple[float, float]:
        """Where the drone stands, from readings taken while it stands still on the ground."""
        if not readings:
            raise ValueError("no Multi-ranger readings provided")
        averaged: dict[str, float | None] = {}
        for side in SIDES:
            values = [m for data in readings if (m := metres(data, side)) is not None]
            # a wall seen in fewer than half of the packets is noise or something passing by
            averaged[side] = sum(values) / len(values) if len(values) * 2 >= len(readings) else None
        position = []
        for axis, low, high, size in self._axes():
            candidates = self._candidates(averaged, low, high, size)
            if not candidates:
                raise ValueError(f"no wall within {MAX_RANGE} m along {axis}")
            if len(candidates) == 2 and abs(candidates[0] - candidates[1]) > AGREE:
                raise ValueError(
                    f"the {low} and {high} walls disagree on {axis} by"
                    f" {abs(candidates[0] - candidates[1]) * 100:.0f} cm:"
                    " is the drone facing +x, is the room size right, is something in the way?"
                )
            position.append(sum(candidates) / len(candidates))
        x, y = position
        self._walls = averaged
        self._last_raw = dict(averaged)  # a copy: the jump filter changes the two apart
        self._position = (x, y)
        return x, y

    def update(self, data: dict[str, float]) -> tuple[float, float] | None:
        """The position from one log packet; None when an axis cannot be measured."""
        self._filter_and_update_walls(data)
        previous = self._position
        position = []
        for k, (_, low, high, size) in enumerate(self._axes()):
            candidates = self._candidates(self._walls, low, high, size)
            value = self._choose(candidates, None if previous is None else previous[k])
            if value is None:
                return None
            position.append(value)
        x, y = position
        self._position = (x, y)
        return x, y

    def _axes(self) -> list[tuple[str, str, str, float]]:
        """(axis, side measuring from 0, side measuring from the far wall, room size)."""
        return [
            ("x", "back", "front", self._room.length),
            ("y", "right", "left", self._room.width),
        ]

    @staticmethod
    def _candidates(
        walls: dict[str, float | None], low: str, high: str, size: float
    ) -> list[float]:
        result = []
        if (wall := walls[low]) is not None:
            result.append(wall + SENSOR_OFFSET)
        if (wall := walls[high]) is not None:
            result.append(size - wall - SENSOR_OFFSET)
        return result

    @staticmethod
    def _choose(candidates: list[float], previous: float | None) -> float | None:
        if not candidates:
            return None
        if len(candidates) == 1:
            return candidates[0]
        a, b = candidates
        if abs(a - b) <= AGREE:
            return (a + b) / 2
        if previous is None:
            return None  # one of them sees something else, and nothing tells which
        return min(candidates, key=lambda value: abs(value - previous))

    def _filter_and_update_walls(self, data: dict[str, float]) -> None:
        """A single jump keeps the previous reading; a real change passes next time."""
        for side in SIDES:
            wall = metres(data, side)
            last = self._last_raw[side]
            self._last_raw[side] = wall
            if wall is None or last is None or abs(wall - last) <= JUMP:
                self._walls[side] = wall
