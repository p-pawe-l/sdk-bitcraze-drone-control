"""Hover with a Lighthouse swarm: uv run python experiments/lighthouse_back_and_forth.py."""

import argparse
import time
from bisect import bisect_left

from sdk_bitcraze_drone_control import ConsoleLogger, Drone, SwarmSDK
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneFactory import CflibDroneFactory
from sdk_bitcraze_drone_control.data_model.Position import Position

HEIGHT_M = 0.7
HOVER_S = 3.0
# Crazyflie LiPo voltage curve (pm_stm32f4.c), extended to full charge at 4.20 V.
CHARGE_CURVE_V = (3.00, 3.78, 3.83, 3.87, 3.89, 3.92, 3.96, 4.00, 4.04, 4.10, 4.20)


def battery_percent(voltage_v: float) -> int:
    """Estimate the resting charge of a single-cell LiPo from its voltage.

    Args:
        voltage_v: Battery voltage in volts before takeoff.

    Returns:
        Estimated charge from 0 to 100 percent.

    Raises:
        None.
    """
    upper = bisect_left(CHARGE_CURVE_V, voltage_v)
    if upper == 0:
        return 0
    if upper == len(CHARGE_CURVE_V):
        return 100
    low_v, high_v = CHARGE_CURVE_V[upper - 1 : upper + 1]
    fraction = (voltage_v - low_v) / (high_v - low_v)
    return round(10 * (upper - 1 + fraction))


def show_battery(drone: Drone) -> None:
    """Print the resting battery estimate for one connected drone.

    Args:
        drone: Connected drone with telemetry.

    Returns:
        None.

    Raises:
        RuntimeError: If telemetry is unavailable.
    """
    voltage_v = drone.state().readings.battery_v
    print(f"[{drone.id}] Battery: ~{battery_percent(voltage_v)}% ({voltage_v:.2f} V)")


def main(scan_only: bool = False) -> None:
    """Show detected radio links and batteries before the optional swarm flight.

    Args:
        scan_only: Read batteries without arming or flying.

    Returns:
        None.

    Raises:
        SystemExit: If no radio links are found, the swarm is too small or preflight fails.
        RuntimeError: If the flight controller rejects a command.
    """
    with SwarmSDK(CflibDroneFactory(), ConsoleLogger()) as sdk:
        # A USB connection and a radio link can belong to the same physical drone.
        links = {info.name: info for info in sdk.scan() if info.name.startswith("radio://")}
        if not links:
            raise SystemExit("No Crazyflie radio links found")
        for uri in links:
            print(f"Found: {uri}")

        if scan_only or len(links) == 1:
            for info in links.values():
                show_battery(sdk.connect(info))
            if scan_only:
                return
            raise SystemExit(
                "Only one radio link found. Check each drone separately with --scan-only."
            )

        swarm = sdk.connect_swarm(list(links.values()))
        for drone in swarm.drones():
            show_battery(drone)
            drone._ctrl.lazy_init()

        for drone_id, ready in swarm.prepare().items():
            if not ready:
                raise SystemExit(f"Cannot prepare drone: {drone_id}")

        swarm.takeoff(height=HEIGHT_M)
        swarm.wait()
        time.sleep(HOVER_S)

        ch60_home: Position = swarm._drones["ch60"]._ctrl.get_position()
        ch80_home: Position = swarm._drones["ch80"]._ctrl.get_position()

        swarm.goto(
            targets={
                "ch60": Position(ch60_home.x, ch60_home.y, HEIGHT_M + 0.3),
                "ch80": Position(ch80_home.x, ch80_home.y, HEIGHT_M - 0.3),
            }
        )
        swarm.wait()
        time.sleep(HOVER_S)

        swarm.goto(
            targets={
                "ch60": Position(ch80_home.x, ch80_home.y, HEIGHT_M + 0.3),
                "ch80": Position(ch60_home.x, ch60_home.y, HEIGHT_M - 0.3),
            }
        )
        swarm.wait()
        time.sleep(HOVER_S)

        swarm.goto(
            targets={
                "ch60": Position(ch80_home.x, ch80_home.y, HEIGHT_M),
                "ch80": Position(ch60_home.x, ch60_home.y, HEIGHT_M),
            }
        )
        swarm.wait()
        time.sleep(HOVER_S)

        swarm.land()
        swarm.wait()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan-only", action="store_true", help="Show links and batteries only")
    main(scan_only=parser.parse_args().scan_only)
