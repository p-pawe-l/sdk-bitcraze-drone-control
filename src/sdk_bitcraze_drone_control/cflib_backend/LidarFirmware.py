"""Setting up the drone's firmware to fly on the position measured from the walls.

The drone flies itself: its Kalman estimator joins the IMU, the Z-ranger and the
position from the walls, its PID controller holds that position, and its high-level
commander turns each target into a smooth trajectory. This module checks that the drone
has what that needs, switches it on, and starts the log of the Multi-ranger.

How much the Kalman trusts the walls is WALL_POSITION_UNCERTAINTY_METRES: the standard
deviation it assumes for every position sent. Motion capture systems use 0.01 m; the
walls are noisier and arrive later.

Before every flight the Kalman estimator is reset at the position measured on the
ground, so that it does not have to jump there from (0, 0) right before the takeoff.
It is reset facing +x, as every drone stands in the room frame.
"""

import time
from collections.abc import Callable

from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig

from sdk_bitcraze_drone_control.cflib_backend.ExternalPositionFeeder import (
    RANGES_LOG_VARIABLES,
)

REQUIRED_DECKS = ("bcMultiranger", "bcZRanger2")
KALMAN_ESTIMATOR = "2"
PID_CONTROLLER = "1"
ENABLED = "1"
DISABLED = "0"
WALL_POSITION_UNCERTAINTY_METRES = 0.05
FIRMWARE_SETTINGS = {
    "stabilizer.estimator": KALMAN_ESTIMATOR,
    "stabilizer.controller": PID_CONTROLLER,
    "commander.enHighLevel": ENABLED,
    "locSrv.extPosStdDev": str(WALL_POSITION_UNCERTAINTY_METRES),
}
KALMAN_PARAMETERS = [
    "kalman.initialX",
    "kalman.initialY",
    "kalman.initialZ",
    "kalman.initialYaw",
    "kalman.resetEstimation",
]
RANGES_LOG_PERIOD_MILLISECONDS = 50
KALMAN_RESET_PULSE_SECONDS = 0.1
FLOOR_HEIGHT = 0.0
YAW_FACING_X = 0.0


def check_required_decks(crazyflie: Crazyflie, drone_id: str) -> None:
    missing_decks = [
        deck for deck in REQUIRED_DECKS if int(crazyflie.param.get_value(f"deck.{deck}")) != 1
    ]
    if missing_decks:
        raise ConnectionError(f"{drone_id}: no deck {', '.join(missing_decks)}")


def check_firmware_parameters(crazyflie: Crazyflie, drone_id: str) -> None:
    needed_parameters = [*FIRMWARE_SETTINGS, *KALMAN_PARAMETERS]
    unknown_parameters = [
        name
        for name in needed_parameters
        if crazyflie.param.toc.get_element_by_complete_name(name) is None
    ]
    if unknown_parameters:
        raise ConnectionError(f"{drone_id}: the firmware has no {', '.join(unknown_parameters)}")


def apply_firmware_settings(crazyflie: Crazyflie) -> None:
    for name, value in FIRMWARE_SETTINGS.items():
        crazyflie.param.set_value(name, value)


def start_ranges_log(
    crazyflie: Crazyflie, receive_packet: Callable[[int, dict[str, float], object], None]
) -> LogConfig:
    ranges_log = LogConfig(name="ranges", period_in_ms=RANGES_LOG_PERIOD_MILLISECONDS)
    for name in RANGES_LOG_VARIABLES:
        ranges_log.add_variable(name, "uint16_t")
    crazyflie.log.add_config(ranges_log)
    ranges_log.data_received_cb.add_callback(receive_packet)
    ranges_log.start()
    return ranges_log


def reset_kalman_at(crazyflie: Crazyflie, x: float, y: float) -> None:
    starting_state = {"X": x, "Y": y, "Z": FLOOR_HEIGHT, "Yaw": YAW_FACING_X}
    for name, value in starting_state.items():
        crazyflie.param.set_value(f"kalman.initial{name}", f"{value:.3f}")
    crazyflie.param.set_value("kalman.resetEstimation", ENABLED)
    time.sleep(KALMAN_RESET_PULSE_SECONDS)
    crazyflie.param.set_value("kalman.resetEstimation", DISABLED)
