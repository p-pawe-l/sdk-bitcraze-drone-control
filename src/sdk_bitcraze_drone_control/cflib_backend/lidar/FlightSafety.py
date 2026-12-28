MAX_TILT_DEGREES = 20.0
MAX_DATA_AGE_SECONDS = 0.5
HEIGHT_MARGIN_METRES = 0.5
MIN_WALL_METRES = 0.3
MIN_CEILING_METRES = 0.4
MIN_FLIGHT_BATTERY_VOLTS = 3.2
MAX_DISTANCE_FROM_HOLD_POINT_METRES = 0.4
SIDE_WALLS = ("front", "back", "left", "right")


class MotorsMustStop(RuntimeError):
    pass


class DroneMustLand(RuntimeError):
    pass


def check_for_motor_cut(
    flight_state: dict[str, float], data_age_seconds: float, flight_height: float
) -> None:
    if data_age_seconds > MAX_DATA_AGE_SECONDS:
        raise MotorsMustStop(f"no sensor data for {data_age_seconds:.1f} s")
    tilt = max(abs(flight_state["stabilizer.roll"]), abs(flight_state["stabilizer.pitch"]))
    if tilt > MAX_TILT_DEGREES:
        raise MotorsMustStop(f"tilted {tilt:.0f} degrees")
    height = flight_state["stateEstimate.z"]
    if height > flight_height + HEIGHT_MARGIN_METRES:
        raise MotorsMustStop(f"too high: {height:.2f} m")


def check_for_landing(
    walls: dict[str, float | None], battery_volts: float, distance_from_hold_point: float
) -> None:
    for side in SIDE_WALLS:
        if (wall := walls[side]) is not None and wall < MIN_WALL_METRES:
            raise DroneMustLand(f"{side} wall at {wall:.2f} m")
    if (ceiling := walls["up"]) is not None and ceiling < MIN_CEILING_METRES:
        raise DroneMustLand(f"ceiling at {ceiling:.2f} m")
    if battery_volts < MIN_FLIGHT_BATTERY_VOLTS:
        raise DroneMustLand(f"battery at {battery_volts:.2f} V")
    if distance_from_hold_point > MAX_DISTANCE_FROM_HOLD_POINT_METRES:
        raise DroneMustLand(f"{distance_from_hold_point:.2f} m away from the hold point")
