import threading
import time
from collections import deque

from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig

from sdk_bitcraze_drone_control.cflib_backend.lidar.WallPosition import RangesPacket

FLIGHT_STATE_VARIABLES = {
    "stabilizer.roll": "float",
    "stabilizer.pitch": "float",
    "stateEstimate.z": "float",
    "pm.vbat": "float",
    "range.zrange": "uint16_t",
}
RANGES_VARIABLES = [f"range.{side}" for side in ("front", "back", "left", "right", "up")]
FLIGHT_STATE_PERIOD_MILLISECONDS = 20
RANGES_PERIOD_MILLISECONDS = 50
MAX_WAITING_RANGES_PACKETS = 50
POLL_SECONDS = 0.02


class LidarLogs:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._flight_state: dict[str, float] = {}
        self._flight_state_time = -float("inf")
        self._latest_ranges_packet: RangesPacket | None = None
        self._waiting_ranges_packets: deque[RangesPacket] = deque(maxlen=MAX_WAITING_RANGES_PACKETS)
        self._log_configs: list[LogConfig] = []

    def start(self, crazyflie: Crazyflie) -> None:
        flight_state_log = LogConfig("lidar_flight_state", FLIGHT_STATE_PERIOD_MILLISECONDS)
        for name, kind in FLIGHT_STATE_VARIABLES.items():
            flight_state_log.add_variable(name, kind)
        ranges_log = LogConfig("lidar_ranges", RANGES_PERIOD_MILLISECONDS)
        for name in RANGES_VARIABLES:
            ranges_log.add_variable(name, "uint16_t")
        flight_state_log.data_received_cb.add_callback(
            lambda _timestamp, data, _config: self._store_flight_state(data)
        )
        ranges_log.data_received_cb.add_callback(
            lambda _timestamp, data, _config: self._store_ranges_packet(data)
        )
        for log_config in (flight_state_log, ranges_log):
            crazyflie.log.add_config(log_config)
            log_config.start()
            self._log_configs.append(log_config)

    def stop(self) -> None:
        for log_config in self._log_configs:
            log_config.stop()
        self._log_configs.clear()

    def wait_for_first_packets(self, timeout_seconds: float) -> bool:
        deadline = time.monotonic() + timeout_seconds
        while time.monotonic() < deadline:
            with self._lock:
                if self._flight_state and self._latest_ranges_packet is not None:
                    return True
            time.sleep(POLL_SECONDS)
        return False

    def flight_state(self) -> tuple[dict[str, float], float]:
        with self._lock:
            return dict(self._flight_state), self._flight_state_time

    def latest_ranges_packet(self) -> RangesPacket | None:
        with self._lock:
            return self._latest_ranges_packet

    def take_new_ranges_packets(self) -> list[RangesPacket]:
        with self._lock:
            packets = list(self._waiting_ranges_packets)
            self._waiting_ranges_packets.clear()
        return packets

    def _store_flight_state(self, data: dict[str, float]) -> None:
        with self._lock:
            self._flight_state = data
            self._flight_state_time = time.monotonic()

    def _store_ranges_packet(self, data: RangesPacket) -> None:
        with self._lock:
            self._latest_ranges_packet = data
            self._waiting_ranges_packets.append(data)
