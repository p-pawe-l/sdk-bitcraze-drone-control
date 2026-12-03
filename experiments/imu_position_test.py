"""Position from the IMU alone: acceleration integrated twice. Never arms or flies.

The velocity fades to 0 only while the drone looks still. Moving at a steady speed
looks still to an IMU too, so slow drift is NOT detected.

Take the propellers off, keep the drone still while it calibrates, then move it by hand:
uv run python experiments/imu_position_test.py radio://0/80/2M
"""

import argparse
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

from sdk_bitcraze_drone_control.cflib_backend.ImuPosition import (
    CALIBRATION,
    FRICTION,
    IMU_VARIABLES,
    STILL_ACCELERATION,
    STILL_ROTATION,
    ImuPosition,
)

DURATION = 30.0  # s, after calibration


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
        for name in IMU_VARIABLES:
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
