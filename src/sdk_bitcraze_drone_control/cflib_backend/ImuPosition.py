"""Position from the IMU alone: the acceleration integrated twice.

The drone first stands still for CALIBRATION seconds: the mean acceleration it reads then
is its error (bias, and a level that is not quite level) and is taken off every later
reading. While the drone looks still (STILL_TIME without acceleration or rotation above
the thresholds) the velocity fades to 0 by exp(-friction * time): that stops the error
from growing while the drone stands. Moving at a steady speed looks still too, so a slow
steady drift is NOT seen, and in the air the estimate wanders off within seconds.

Feed it log packets of IMU_VARIABLES (every 10 ms) through on_data; cflib's thread does,
so every reading method takes a lock.
"""

import math
import threading
from collections import deque

G = 9.81  # m/s^2
CALIBRATION = 3.0  # s, the drone must not move
FRICTION = 5.0  # 1/s, while still the velocity fades by exp(-friction * time); 0 turns it off
STILL_TIME = 0.2  # s, how long the drone must look still
STILL_ACCELERATION = 0.04  # m/s^2, less than this in every axis looks still
STILL_ROTATION = 2.0  # deg, less change than this within STILL_TIME looks still
MAX_GAP = 0.1  # s, longer gaps between packets are counted as lost data
# 6 floats = 24 of the 26 bytes one log packet holds
IMU_VARIABLES = ["acc.x", "acc.y", "acc.z", "stabilizer.roll", "stabilizer.pitch", "stabilizer.yaw"]


def world_acceleration(data: dict[str, float]) -> list[float]:
    """Acceleration in m/s^2 in the room's axes (x, y level, z up), without gravity."""
    ax, ay, az = (data[f"acc.{axis}"] * G for axis in "xyz")
    roll = math.radians(data["stabilizer.roll"])
    pitch = -math.radians(data["stabilizer.pitch"])  # the Crazyflie reports nose up as positive
    yaw = math.radians(data["stabilizer.yaw"])
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        cy * cp * ax + (cy * sp * sr - sy * cr) * ay + (cy * sp * cr + sy * sr) * az,
        sy * cp * ax + (sy * sp * sr + cy * cr) * ay + (sy * sp * cr - cy * sr) * az,
        -sp * ax + cp * sr * ay + cp * cr * az - G,
    ]


def to_heading(x: float, y: float, yaw_deg: float) -> tuple[float, float]:
    """A room vector in the axes of a drone heading yaw_deg: forward, left."""
    yaw = math.radians(yaw_deg)
    return (math.cos(yaw) * x + math.sin(yaw) * y, -math.sin(yaw) * x + math.cos(yaw) * y)


class ImuPosition:
    """Integrates acceleration twice, after measuring its error while still."""

    def __init__(
        self,
        friction: float = FRICTION,
        still_acceleration: float = STILL_ACCELERATION,
        still_rotation: float = STILL_ROTATION,
    ) -> None:
        self._friction = friction
        self._still_acceleration = still_acceleration
        self._still_rotation = still_rotation
        self._lock = threading.Lock()
        self._calibrated = threading.Event()
        self.window_acceleration = 0.0  # largest in the last STILL_TIME, m/s^2
        self.window_rotation = 0.0  # largest in the last STILL_TIME, deg
        self.still = False
        self.gaps = 0
        self._window: deque[tuple[int, list[float], list[float]]] = deque()
        self._position = [0.0, 0.0, 0.0]  # m, room axes, from where reset() was called
        self._velocity = [0.0, 0.0, 0.0]  # m/s
        self._acceleration = [0.0, 0.0, 0.0]  # m/s^2, the last one, for the trapezoid
        self._samples: list[list[float]] = []
        self._bias = [0.0, 0.0, 0.0]
        self._start: int | None = None
        self._last: int | None = None
        self._yaw = 0.0  # deg, the latest
        self._start_yaw = 0.0  # deg, at calibration or reset(): the axes of xy()

    @property
    def calibrated(self) -> bool:
        return self._calibrated.is_set()

    def wait_calibrated(self, timeout: float) -> bool:
        """Waits for the calibration; False when it did not end within timeout seconds."""
        return self._calibrated.wait(timeout)

    @property
    def position(self) -> list[float]:
        """m in the room's axes (x, y, z) since the calibration or reset()."""
        with self._lock:
            return list(self._position)

    @property
    def velocity(self) -> list[float]:
        """m/s in the room's axes."""
        with self._lock:
            return list(self._velocity)

    def reset(self) -> None:
        """Starts again from here at rest; keeps the calibration. Call it just before takeoff."""
        with self._lock:
            self._position = [0.0, 0.0, 0.0]
            self._velocity = [0.0, 0.0, 0.0]
            self._acceleration = [0.0, 0.0, 0.0]  # else the next step starts from it
            self._window.clear()
            self.still = False
            self._start_yaw = self._yaw

    def xy(self) -> tuple[float, float]:
        """m forward and left, in the heading the drone had at reset() (or calibration)."""
        with self._lock:
            return to_heading(self._position[0], self._position[1], self._start_yaw)

    def body_state(self) -> tuple[float, float, float, float]:
        """Position (m) and velocity (m/s), forward and left in the drone's present heading:
        what a roll and pitch correction acts on."""
        with self._lock:
            x, y = to_heading(self._position[0], self._position[1], self._yaw)
            vx, vy = to_heading(self._velocity[0], self._velocity[1], self._yaw)
        return x, y, vx, vy

    def on_data(self, timestamp: int, data: dict[str, float], _config: object = None) -> None:
        """`timestamp` is the drone's own clock in ms."""
        raw = world_acceleration(data)
        with self._lock:
            self._yaw = data["stabilizer.yaw"]
            if self._start is None:
                self._start = timestamp
            if not self._calibrated.is_set():
                self._samples.append(raw)
                if timestamp - self._start >= CALIBRATION * 1000:
                    count = len(self._samples)
                    self._bias = [sum(s[i] for s in self._samples) / count for i in range(3)]
                    self._samples = []
                    self._last = timestamp
                    self._start_yaw = self._yaw
                    self._calibrated.set()
                return

            assert self._last is not None  # set by the calibration
            dt = (timestamp - self._last) / 1000
            self._last = timestamp
            if dt <= 0:
                return  # a repeated or out of order packet
            if dt > MAX_GAP:
                self.gaps += 1
            corrected = [raw[i] - self._bias[i] for i in range(3)]
            angles = [data[f"stabilizer.{name}"] for name in ("roll", "pitch", "yaw")]
            self.still = self._is_still(timestamp, corrected, angles)
            fade = math.exp(-self._friction * dt) if self.still else 1.0
            for i in range(3):
                acceleration = corrected[i]
                velocity = (
                    self._velocity[i] * fade + (self._acceleration[i] + acceleration) / 2 * dt
                )
                self._position[i] += (self._velocity[i] + velocity) / 2 * dt
                self._velocity[i] = velocity
                self._acceleration[i] = acceleration

    def _is_still(self, timestamp: int, acceleration: list[float], angles: list[float]) -> bool:
        """True when nothing accelerated or turned during the last STILL_TIME."""
        window = self._window
        window.append((timestamp, acceleration, angles))
        # keep just enough packets to cover STILL_TIME
        while len(window) > 1 and timestamp - window[1][0] >= STILL_TIME * 1000:
            window.popleft()
        self.window_acceleration = max(abs(a) for _, values, _ in window for a in values)
        # difference wrapped to +-180, yaw jumps there
        self.window_rotation = max(
            abs((now[i] - angles[i] + 180) % 360 - 180) for _, _, now in window for i in range(3)
        )
        return (
            timestamp - window[0][0] >= STILL_TIME * 1000
            and self.window_acceleration <= self._still_acceleration
            and self.window_rotation <= self._still_rotation
        )
