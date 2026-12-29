"""Run with one Lighthouse drone: uv run python examples/demo_lighthouse_back_and_forth.py."""

import math
import time

from sdk_bitcraze_drone_control import ConsoleLogger, Position, SwarmSDK
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneFactory import CflibDroneFactory

HEIGHT_M = 0.5
DISTANCE_M = 0.5
HOVER_S = 3.0


def main() -> None:
    """Fly backward, hover, return above the takeoff point and land.

    Args:
        None.

    Returns:
        None.

    Raises:
        SystemExit: If the scan finds other than one drone or preflight fails.
        RuntimeError: If the flight controller rejects a command.
    """
    with SwarmSDK(CflibDroneFactory(), ConsoleLogger()) as sdk:
        drones = sdk.scan()
        if len(drones) != 1:
            raise SystemExit(f"Expected one Lighthouse drone, found {len(drones)}")
        drone = sdk.connect(drones[0])
        drone._ctrl.lazy_init()
        if not drone.prepare():
            raise SystemExit("Preflight check failed")

        start = drone.state().readings
        home = Position(start.position.x, start.position.y, HEIGHT_M)
        # Convert the drone's backward direction into Lighthouse coordinates.
        yaw_rad = math.radians(start.yaw)
        behind = Position(
            home.x - DISTANCE_M * math.cos(yaw_rad),
            home.y - DISTANCE_M * math.sin(yaw_rad),
            HEIGHT_M,
        )

        drone.takeoff(HEIGHT_M)
        drone.wait()
        drone.goto(behind)
        drone.wait()
        time.sleep(HOVER_S)
        drone.goto(home)
        drone.wait()
        drone.land()
        drone.wait()


if __name__ == "__main__":
    main()
