"""Helper for the demos: prints where the drones are while they move."""

import time

from sdk_bitcraze_drone_control import Drone


def show_until_done(*drones: Drone, every: float = 0.5) -> None:
    while any(drone.is_moving() for drone in drones):
        cells = []
        for drone in drones:
            p = drone.state().readings.position
            cells.append(f"{drone.id}: ({p.x:5.2f}, {p.y:5.2f}, {p.z:5.2f})")
        print("    " + "   ".join(cells))
        time.sleep(every)
    for drone in drones:
        drone.wait()  # re-raises an error from the drone's last command
