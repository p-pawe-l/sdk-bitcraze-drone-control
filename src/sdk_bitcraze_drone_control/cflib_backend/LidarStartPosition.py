"""Finding where a Multi-ranger drone stands before it takes off.

While the drone stands still on the ground, the Multi-ranger packets of
GROUND_READING_SECONDS are collected, each one once, and WallPosition averages them into
the start position. The Kalman estimator is then reset there and needs a moment to take
it in, so the drone is ready only once the Kalman's position stays within
SETTLE_TOLERANCE_METRES of the start for SETTLE_STEADY_SECONDS. If that does not happen
within SETTLE_TIMEOUT_SECONDS, something is wrong (no positions reach the drone, or they
disagree with its IMU) and it must not take off.
"""

import math
import time
from collections.abc import Callable

from sdk_bitcraze_drone_control.cflib_backend.ExternalPositionFeeder import (
    ExternalPositionFeeder,
)
from sdk_bitcraze_drone_control.cflib_backend.WallPosition import RangesPacket
from sdk_bitcraze_drone_control.data_model.Position import Position

GROUND_READING_SECONDS = 0.5
SETTLE_TIMEOUT_SECONDS = 5.0
SETTLE_TOLERANCE_METRES = 0.05
SETTLE_STEADY_SECONDS = 0.5
POLL_SECONDS = 0.025


def horizontal_distance(first: Position, second: Position) -> float:
    return math.hypot(first.x - second.x, first.y - second.y)


def collect_ground_packets(feeder: ExternalPositionFeeder) -> list[RangesPacket]:
    packets: list[RangesPacket] = []
    deadline = time.monotonic() + GROUND_READING_SECONDS
    while time.monotonic() < deadline:
        packet = feeder.latest_ranges_packet()
        last_collected_packet = packets[-1] if packets else None
        if packet is not None and packet is not last_collected_packet:
            packets.append(packet)
        time.sleep(POLL_SECONDS)
    return packets


def wait_until_settled_at(start: Position, read_position: Callable[[], Position]) -> bool:
    steady_since: float | None = None
    deadline = time.monotonic() + SETTLE_TIMEOUT_SECONDS
    while (now := time.monotonic()) < deadline:
        if horizontal_distance(read_position(), start) <= SETTLE_TOLERANCE_METRES:
            steady_since = steady_since or now
            if now - steady_since >= SETTLE_STEADY_SECONDS:
                return True
        else:
            steady_since = None
        time.sleep(POLL_SECONDS)
    return False
