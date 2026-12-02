"""Demo: two drones take off together, fly side by side and land where they started.

Runs on simulated hardware: uv run python examples/demo_swarm.py
"""

from telemetry import show_until_done

from sdk_bitcraze_drone_control import (
    ConsoleLogger,
    MockDroneFactory,
    MultiLogger,
    Position,
    SwarmSDK,
    TextFileLogger,
)

factory = MockDroneFactory()
factory.add_drone("cf1", start=Position(0.0, 0.0, 0.0))
factory.add_drone("cf2", start=Position(1.0, 0.0, 0.0))
logger = MultiLogger(ConsoleLogger(), TextFileLogger("logs/demo_swarm.log"))

with SwarmSDK(factory, logger) as sdk:
    swarm = sdk.connect_swarm(sdk.scan())
    ready = swarm.prepare()
    if not all(ready.values()):
        raise SystemExit(f"Preflight check failed: {ready}")

    home = {drone_id: state.readings.position for drone_id, state in swarm.states().items()}
    drones = swarm.drones()

    swarm.takeoff(height=0.5)
    show_until_done(*drones)

    # Every drone flies one metre forward, at the same time.
    swarm.goto({drone_id: Position(p.x, p.y + 1.0, 0.5) for drone_id, p in home.items()})
    show_until_done(*drones)

    swarm.goto({drone_id: Position(p.x, p.y, 0.5) for drone_id, p in home.items()})
    show_until_done(*drones)

    swarm.land()
    show_until_done(*drones)

    for drone_id, state in swarm.states().items():
        print(f"{drone_id}: {state.flight.name} at {state.readings.position}")
