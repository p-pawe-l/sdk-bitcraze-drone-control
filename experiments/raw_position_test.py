"""Prints position and IMU data straight from cflib, without our SDK. Never arms or flies.

Take the propellers off, then move the drone by hand:
uv run python experiments/raw_position_test.py [radio://0/80/2M]
"""

import sys
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

URI = sys.argv[1] if len(sys.argv) > 1 else "radio://0/80/2M"
DURATION = 30.0  # s
# One log packet holds at most 26 bytes, i.e. 6 floats.
BLOCKS = {
    "position": ["stateEstimate.x", "stateEstimate.y", "stateEstimate.z"],
    "kalman": ["kalman.stateX", "kalman.stateY", "kalman.varX", "kalman.varY"],
    "imu": ["acc.x", "acc.y", "acc.z", "stabilizer.roll", "stabilizer.pitch"],
}

latest: dict[str, float] = {}

cflib.crtp.init_drivers()
with SyncCrazyflie(URI, cf=Crazyflie(rw_cache="./cache")) as scf:
    scf.wait_for_params()
    print("estimator:", scf.cf.param.get_value("stabilizer.estimator"))
    for deck in ("bcFlow", "bcFlow2", "bcZRanger2", "bcLighthouse4", "bcLoco", "bcDWM1000"):
        print(f"deck.{deck}:", scf.cf.param.get_value(f"deck.{deck}"))

    configs = []
    for block_name, variables in BLOCKS.items():
        config = LogConfig(name=block_name, period_in_ms=100)
        for variable in variables:
            config.add_variable(variable, "float")
        scf.cf.log.add_config(config)
        config.data_received_cb.add_callback(lambda _time, data, _config: latest.update(data))
        config.start()
        configs.append(config)

    try:
        end = time.monotonic() + DURATION
        while time.monotonic() < end:
            time.sleep(0.2)
            print("  ".join(f"{name}={v:.3f}" for name, v in latest.items()))
    finally:
        for config in configs:
            config.stop()
