"""Prototype flight on real drones: take off, fly 0.5 m forward and back, land.

uv run python experiments/prototype_flight.py            # one drone
uv run python experiments/prototype_flight.py --count 2  # two drones together

Ctrl+C stops the drones and lands them.
"""

import argparse

from sdk_bitcraze_drone_control import ConsoleLogger, Position, SwarmSDK
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneFactory import CflibDroneFactory

HEIGHT = 0.3
DISTANCE = 0.5

parser = argparse.ArgumentParser()
parser.add_argument("--count", type=int, default=1, help="how many drones to fly")
args = parser.parse_args()

with SwarmSDK(CflibDroneFactory(), ConsoleLogger()) as sdk:
    infos = sdk.scan()
    print(f"Found: {[info.name for info in infos]}")
    if len(infos) < args.count:
        raise SystemExit(f"Need {args.count} drone(s), found {len(infos)}")

    swarm = sdk.connect_swarm(infos[: args.count])
    ready = swarm.prepare()
    if not all(ready.values()):
        raise SystemExit(f"Not ready: {ready}")

    try:
        swarm.takeoff(HEIGHT)
        swarm.wait()
        # Each drone has its own frame: (0, 0) is where it took off.
        swarm.goto({drone.id: Position(DISTANCE, 0.0, HEIGHT) for drone in swarm.drones()})
        swarm.wait()
        swarm.goto({drone.id: Position(0.0, 0.0, HEIGHT) for drone in swarm.drones()})
        swarm.wait()
    except BaseException:  # Ctrl+C included
        print("\n!!! stopping and landing")
        swarm.stop()
        raise
    finally:
        swarm.land()
        swarm.wait()

    for drone_id, state in swarm.states().items():
        print(f"{drone_id}: {state.flight.name} at {state.readings.position}")
