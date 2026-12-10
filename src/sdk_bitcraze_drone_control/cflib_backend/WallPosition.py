"""Position of a drone in the room, measured from its distances to the walls.

The Multi-ranger logs the distance to the nearest obstacle in four directions, in
millimetres. A reading of zero (a failed measurement) or beyond MAX_WALL_DISTANCE_METRES
means that no wall is in range on that side.

Each axis of the room has two walls. Facing +x, the drone measures x from the wall
behind it (x equals the distance behind) and from the wall in front of it (x equals the
room's length minus the distance ahead); y likewise from the walls to its right and to
its left. Both walls give the same coordinate, so when both are in range their average
is more precise, and when they disagree something stands between the drone and one of
them, or the drone is turned.

At the start the drone stands still on the ground, and its position must be certain:
every axis needs a wall, both walls of an axis must agree, and a wall counts only when
it was seen in at least half of the packets. In flight the position follows the drone
packet by packet: a single sudden jump of one reading is taken as noise, and when the
two walls disagree, the one closer to the previous position wins.

The sensors sit SENSOR_OFFSET_METRES from the drone's centre; that offset has not been
measured yet.
"""

from typing import NamedTuple

from sdk_bitcraze_drone_control.cflib_backend.Room import Room

SIDES = ("front", "back", "left", "right")
MILLIMETRES_PER_METRE = 1000
MAX_WALL_DISTANCE_METRES = 3.0
NOISE_JUMP_METRES = 0.25
WALL_AGREEMENT_METRES = 0.10
SENSOR_OFFSET_METRES = 0.0

RangesPacket = dict[str, float]
WallDistances = dict[str, float | None]


class Axis(NamedTuple):
    name: str
    side_facing_origin: str
    side_facing_far_wall: str
    room_size: float


def wall_distance(ranges_packet: RangesPacket, side: str) -> float | None:
    distance = ranges_packet[f"range.{side}"] / MILLIMETRES_PER_METRE
    wall_in_range = 0 < distance <= MAX_WALL_DISTANCE_METRES
    return distance if wall_in_range else None


def visible_walls(ranges_packet: RangesPacket) -> dict[str, float]:
    distances = {side: wall_distance(ranges_packet, side) for side in SIDES}
    return {side: distance for side, distance in distances.items() if distance is not None}


def walls_agree(first_position: float, second_position: float) -> bool:
    return abs(first_position - second_position) <= WALL_AGREEMENT_METRES


def is_noise_jump(new_distance: float | None, previous_distance: float | None) -> bool:
    if new_distance is None or previous_distance is None:
        return False
    return abs(new_distance - previous_distance) > NOISE_JUMP_METRES


class WallPosition:
    def __init__(self, room: Room) -> None:
        self._x_axis = Axis("x", "back", "front", room.length)
        self._y_axis = Axis("y", "right", "left", room.width)
        self._filtered_walls: WallDistances = dict.fromkeys(SIDES)
        self._last_raw_walls: WallDistances = dict.fromkeys(SIDES)
        self._last_position: tuple[float, float] | None = None

    def find_start_position(self, ground_packets: list[RangesPacket]) -> tuple[float, float]:
        if not ground_packets:
            raise ValueError("no Multi-ranger readings provided")
        walls = self._average_walls(ground_packets)
        x = self._certain_position_on(self._x_axis, walls)
        y = self._certain_position_on(self._y_axis, walls)
        self._filtered_walls = walls
        self._last_raw_walls = dict(walls)
        self._last_position = (x, y)
        return x, y

    def update_position(self, ranges_packet: RangesPacket) -> tuple[float, float] | None:
        self._filter_noise_jumps(ranges_packet)
        previous_x, previous_y = self._last_position or (None, None)
        x = self._likely_position_on(self._x_axis, previous_x)
        y = self._likely_position_on(self._y_axis, previous_y)
        if x is None or y is None:
            return None
        self._last_position = (x, y)
        return x, y

    @staticmethod
    def _average_walls(ground_packets: list[RangesPacket]) -> WallDistances:
        averaged: WallDistances = {}
        for side in SIDES:
            distances = [
                distance
                for packet in ground_packets
                if (distance := wall_distance(packet, side)) is not None
            ]
            seen_often_enough = len(distances) * 2 >= len(ground_packets)
            averaged[side] = sum(distances) / len(distances) if seen_often_enough else None
        return averaged

    @staticmethod
    def _candidate_positions(axis: Axis, walls: WallDistances) -> list[float]:
        positions = []
        if (distance_to_origin_wall := walls[axis.side_facing_origin]) is not None:
            positions.append(distance_to_origin_wall + SENSOR_OFFSET_METRES)
        if (distance_to_far_wall := walls[axis.side_facing_far_wall]) is not None:
            positions.append(axis.room_size - distance_to_far_wall - SENSOR_OFFSET_METRES)
        return positions

    def _certain_position_on(self, axis: Axis, walls: WallDistances) -> float:
        candidates = self._candidate_positions(axis, walls)
        if not candidates:
            raise ValueError(f"no wall within {MAX_WALL_DISTANCE_METRES} m along {axis.name}")
        if len(candidates) == 2 and not walls_agree(*candidates):
            difference_centimetres = abs(candidates[0] - candidates[1]) * 100
            raise ValueError(
                f"the {axis.side_facing_origin} and {axis.side_facing_far_wall} walls disagree"
                f" on {axis.name} by {difference_centimetres:.0f} cm: is the drone facing +x,"
                " is the room size right, is something in the way?"
            )
        return sum(candidates) / len(candidates)

    def _likely_position_on(self, axis: Axis, previous_position: float | None) -> float | None:
        candidates = self._candidate_positions(axis, self._filtered_walls)
        if not candidates:
            return None
        if len(candidates) == 1:
            return candidates[0]
        if walls_agree(*candidates):
            return sum(candidates) / len(candidates)
        if previous_position is None:
            return None
        return min(candidates, key=lambda candidate: abs(candidate - previous_position))

    def _filter_noise_jumps(self, ranges_packet: RangesPacket) -> None:
        for side in SIDES:
            new_distance = wall_distance(ranges_packet, side)
            previous_distance = self._last_raw_walls[side]
            self._last_raw_walls[side] = new_distance
            if not is_noise_jump(new_distance, previous_distance):
                self._filtered_walls[side] = new_distance
