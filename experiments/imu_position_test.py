"""Position from the IMU alone: acceleration integrated twice. Never arms or flies.

The velocity fades to 0 only while the drone looks still. Moving at a steady speed
looks still to an IMU too, so slow drift is NOT detected.

Take the propellers off, keep the drone still while it calibrates, then move it by hand:
uv run python experiments/imu_position_test.py radio://0/80/2M
"""

import argparse
import math
import time
from collections import deque

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

G = 9.81  # m/s^2
CALIBRATION = 3.0  # s, the drone must not move
DURATION = 30.0  # s, after calibration
FRICTION = 5.0  # 1/s, while still the velocity fades by exp(-friction * time); 0 turns it off
STILL_TIME = 0.2  # s, how long the drone must look still
STILL_ACCELERATION = 0.4  # m/s^2, less than this in every axis looks still
STILL_ROTATION = 2.0  # deg, less change than this within STILL_TIME looks still
MAX_GAP = 0.1  # s, longer gaps between packets are counted as lost data
# 6 floats = 24 of the 26 bytes one log packet holds
VARIABLES = ["acc.x", "acc.y", "acc.z", "stabilizer.roll", "stabilizer.pitch", "stabilizer.yaw"]


def world_acceleration(data: dict[str, float]) -> list[float]:
    """Acceleration in m/s^2 in the room's axes, without gravity."""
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


class ImuPosition:
    """Integrates acceleration twice, after measuring its error while still."""

    def __init__(
        self,
        friction: float = FRICTION,
        still_acceleration: float = STILL_ACCELERATION,
        still_rotation: float = STILL_ROTATION,
    ) -> None:
        self._still_acceleration = still_acceleration
        self._still_rotation = still_rotation
        self.window_acceleration = 0.0  # largest in the last STILL_TIME, m/s^2
        self.window_rotation = 0.0  # largest in the last STILL_TIME, deg
        self._friction = friction
        self.still = False
        self._window: deque[tuple[int, list[float], list[float]]] = deque()
        self.position = [0.0, 0.0, 0.0]
        self.velocity = [0.0, 0.0, 0.0]
        self.acceleration = [0.0, 0.0, 0.0]
        self.calibrated = False
        self.gaps = 0
        self._samples: list[list[float]] = []
        self._bias = [0.0, 0.0, 0.0]
        self._start: int | None = None
        self._last: int | None = None

    def on_data(self, timestamp: int, data: dict[str, float], _config: object = None) -> None:
        """`timestamp` is the drone's own clock in ms."""
        raw = world_acceleration(data)
        if self._start is None:
            self._start = timestamp
        if not self.calibrated:
            self._samples.append(raw)
            if timestamp - self._start >= CALIBRATION * 1000:
                count = len(self._samples)
                self._bias = [sum(s[i] for s in self._samples) / count for i in range(3)]
                self._last = timestamp
                self.calibrated = True
            return

        dt = (timestamp - self._last) / 1000
        self._last = timestamp
        if dt > MAX_GAP:
            self.gaps += 1
        corrected = [raw[i] - self._bias[i] for i in range(3)]
        angles = [data[f"stabilizer.{name}"] for name in ("roll", "pitch", "yaw")]
        self.still = self._is_still(timestamp, corrected, angles)
        fade = math.exp(-self._friction * dt) if self.still else 1.0
        for i in range(3):
            acceleration = corrected[i]
            velocity = self.velocity[i] * fade + (self.acceleration[i] + acceleration) / 2 * dt
            self.position[i] += (self.velocity[i] + velocity) / 2 * dt
            self.velocity[i] = velocity
            self.acceleration[i] = acceleration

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


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("uri", nargs="?", default="radio://0/80/2M")
    parser.add_argument("--friction", type=float, default=FRICTION, help="1/s, 0 turns it off")
    parser.add_argument("--still-acc", type=float, default=STILL_ACCELERATION, help="m/s^2")
    parser.add_argument("--still-rot", type=float, default=STILL_ROTATION, help="degrees")
    args = parser.parse_args()
    if min(args.friction, args.still_acc, args.still_rot) < 0:
        parser.error("options must not be negative")
    cflib.crtp.init_drivers()
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache="./cache")) as scf:
        scf.wait_for_params()
        imu = ImuPosition(args.friction, args.still_acc, args.still_rot)
        config = LogConfig(name="imu", period_in_ms=10)
        for name in VARIABLES:
            config.add_variable(name, "float")
        scf.cf.log.add_config(config)
        config.data_received_cb.add_callback(imu.on_data)
        print("Calibrating, do not move the drone...")
        config.start()
        try:
            deadline = time.monotonic() + 3 * CALIBRATION
            while not imu.calibrated:
                if time.monotonic() > deadline:
                    raise SystemExit("No IMU data from the drone")
                time.sleep(0.05)
            print("Ready: move the drone")
            start = time.monotonic()
            while (elapsed := time.monotonic() - start) < DURATION:
                p, v = imu.position, imu.velocity
                print(
                    f"t={elapsed:4.1f}s  position x={p[0]:+.2f} y={p[1]:+.2f} z={p[2]:+.2f} m"
                    f"  velocity x={v[0]:+.2f} y={v[1]:+.2f} z={v[2]:+.2f} m/s"
                    f"  {'STILL' if imu.still else 'moving'}"
                    f"  acc={imu.window_acceleration:.2f} rot={imu.window_rotation:.1f}"
                )
                time.sleep(0.2)
            print(f"Gaps in the data: {imu.gaps}")
        finally:
            config.stop()


if __name__ == "__main__":
    main()
