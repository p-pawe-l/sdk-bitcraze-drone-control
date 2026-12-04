"""Flow deck (Lidar) test: straight lines along x, then along y. Ctrl+C lands.

uv run python experiments/lidar_line.py                 # 0.5 m legs
uv run python experiments/lidar_line.py --distance 0.3  # shorter legs

Take off to 0.3 m, fly DISTANCE forward (+x) and back, then DISTANCE to the
left (+y) and back, land. With the Flow deck positions are relative: taking
off resets them, so (0, 0) is the takeoff point, +x is where the drone faced
at takeoff and +y is its left. Needs a textured floor and good light.
"""

import argparse
import time

from sdk_bitcraze_drone_control import ConsoleLogger, Drone, Position, SwarmSDK
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneFactory import CflibDroneFactory
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType

HEIGHT = 0.3  # m
PAUSE_S = 1.0  # hover between legs, so each line starts from a standstill
CONNECT_TIMEOUT_S = 20.0  # the first connection downloads the drone's variable lists

parser = argparse.ArgumentParser()
parser.add_argument("--distance", type=float, default=0.5, help="length of each leg in m")
args = parser.parse_args()


def fly_to(drone: Drone, name: str, target: Position) -> None:
    drone.goto(target)
    drone.wait()
    time.sleep(PAUSE_S)
    p = drone.state().readings.position
    error_cm = p.distance_to(target) * 100
    print(
        f"{name:>12}: target x={target.x:5.2f} y={target.y:5.2f} z={target.z:5.2f}  "
        f"reached x={p.x:5.2f} y={p.y:5.2f} z={p.z:5.2f}  error {error_cm:.1f} cm"
    )


with SwarmSDK(CflibDroneFactory(), ConsoleLogger()) as sdk:
    infos = sdk.scan()
    for info in infos:
        deck = info.deck_type.name if isinstance(info, CflibDroneInfo) else "?"
        print(f"Found: {info.name}, navigation: {deck}")
    infos = [i for i in infos if isinstance(i, CflibDroneInfo) and i.deck_type is DeckType.LIDAR]
    if not infos:
        raise SystemExit("No drone with a Flow deck found (see the warnings above)")
    drone = sdk.connect(infos[0], CONNECT_TIMEOUT_S)

    if not drone.prepare():  # arms the drone
        raise SystemExit("Preflight check failed, not taking off")

    d = args.distance
    try:
        drone.takeoff(HEIGHT)  # also resets the position: here is (0, 0)
        drone.wait()
        time.sleep(PAUSE_S)
        p = drone.state().readings.position
        print(f"After takeoff: x={p.x:5.2f} y={p.y:5.2f} z={p.z:5.2f}")
        home = Position(p.x, p.y, HEIGHT)
        fly_to(drone, "+x", Position(home.x + d, home.y, HEIGHT))
        fly_to(drone, "back from x", home)
        fly_to(drone, "+y", Position(home.x, home.y + d, HEIGHT))
        fly_to(drone, "back from y", home)
    except BaseException:  # Ctrl+C included
        print("\n!!! stopping and landing")
        drone.stop()
        raise
    finally:
        drone.land()
        drone.wait()

    print(f"Landed at {drone.state().readings.position}")
