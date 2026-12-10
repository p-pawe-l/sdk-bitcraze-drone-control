"""Feeding the drone's Kalman estimator with the position measured from the walls.

The Kalman estimator on the drone joins the IMU with any position it is given from
outside, called an external position (extpos) in the firmware. Here that position
comes from the walls (WallPosition), computed on this computer from the Multi-ranger log.

cflib calls receive_ranges_packet from its own thread for every log packet. It only
stores the packet and wakes the feeder's thread, so cflib is never held up. The feeder's
thread computes the position and sends it to the drone, along with the Z-ranger's
distance to the floor as the height. The Multi-ranger is logged more often than it
measures, so a packet whose wall distances did not change is not sent again: the Kalman
would take each copy for one more measurement and trust it too much.

Being a thread of its own, the feeder also notices when positions stop coming, which a
callback never could. When no position was sent for LOST_AFTER_SECONDS (no packets, or
no wall on an axis), the Kalman is running on the IMU alone and drifting. The feeder
then calls on_lost once, with the reason, and lost_reason keeps that reason until a
position is sent again.
"""

import threading
import time
from collections.abc import Callable

from cflib.crazyflie import Crazyflie

from sdk_bitcraze_drone_control.cflib_backend.WallPosition import (
    MILLIMETRES_PER_METRE,
    SIDES,
    RangesPacket,
    WallPosition,
)

WALL_LOG_VARIABLES = [f"range.{side}" for side in SIDES]
RANGES_LOG_VARIABLES = [*WALL_LOG_VARIABLES, "range.zrange"]
LOST_AFTER_SECONDS = 0.5


class ExternalPositionFeeder:
    def __init__(
        self,
        crazyflie: Crazyflie,
        wall_position: WallPosition,
        on_lost: Callable[[str], None],
        lost_after_seconds: float = LOST_AFTER_SECONDS,
    ) -> None:
        self._crazyflie = crazyflie
        self._wall_position = wall_position
        self._on_lost = on_lost
        self._lost_after_seconds = lost_after_seconds
        self._latest_packet: RangesPacket | None = None
        self._latest_packet_lock = threading.Lock()
        self._packet_arrived = threading.Event()
        self._stop_requested = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_seen_walls: tuple[float, ...] | None = None
        self._last_sent_time = 0.0
        self.lost_reason: str | None = None

    def receive_ranges_packet(
        self, _timestamp: int, ranges_packet: RangesPacket, _log_config: object = None
    ) -> None:
        with self._latest_packet_lock:
            self._latest_packet = ranges_packet
        self._packet_arrived.set()

    def latest_ranges_packet(self) -> RangesPacket | None:
        with self._latest_packet_lock:
            return self._latest_packet

    def is_running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        if self.is_running():
            return
        self._stop_requested.clear()
        self.lost_reason = None
        self._last_seen_walls = None
        self._last_sent_time = time.monotonic()
        self._thread = threading.Thread(
            target=self._send_positions_until_stopped, name="external-position", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop_requested.set()
        self._packet_arrived.set()
        if self._thread is not None:
            self._thread.join()
            self._thread = None

    def _send_positions_until_stopped(self) -> None:
        while not self._stop_requested.is_set():
            self._packet_arrived.wait(self._lost_after_seconds / 2)
            self._packet_arrived.clear()
            packet = self.latest_ranges_packet()
            if packet is not None and self._walls_changed(packet):
                self._send_position_from(packet)
            self._report_if_lost()

    def _walls_changed(self, ranges_packet: RangesPacket) -> bool:
        walls = tuple(ranges_packet[name] for name in WALL_LOG_VARIABLES)
        changed = walls != self._last_seen_walls
        self._last_seen_walls = walls
        return changed

    def _send_position_from(self, ranges_packet: RangesPacket) -> None:
        position = self._wall_position.update_position(ranges_packet)
        if position is None:
            return
        x, y = position
        height = ranges_packet["range.zrange"] / MILLIMETRES_PER_METRE
        self._crazyflie.extpos.send_extpos(x, y, height)
        self._last_sent_time = time.monotonic()
        self.lost_reason = None

    def _report_if_lost(self) -> None:
        seconds_without_position = time.monotonic() - self._last_sent_time
        if self.lost_reason is None and seconds_without_position > self._lost_after_seconds:
            self.lost_reason = f"no position from the walls for {seconds_without_position:.1f} s"
            self._on_lost(self.lost_reason)
