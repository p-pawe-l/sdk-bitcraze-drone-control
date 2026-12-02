"""Demo: the SDK refuses to take off when a drone fails its preflight check.

cf2 has a nearly empty battery, so no drone of the swarm leaves the ground.
Runs on simulated hardware: uv run python examples/demo_refused_takeoff.py
"""

from sdk_bitcraze_drone_control import ConsoleLogger, MockDroneFactory, Position, SwarmSDK

factory = MockDroneFactory()
factory.add_drone("cf1", start=Position(0.0, 0.0, 0.0))
factory.add_drone("cf2", start=Position(1.0, 0.0, 0.0), battery_v=3.2)

with SwarmSDK(factory, ConsoleLogger()) as sdk:
    swarm = sdk.connect_swarm(sdk.scan())
    print(f"Preflight check: {swarm.prepare()}")

    try:
        swarm.takeoff(height=0.5)
    except RuntimeError as error:
        print(f"Refused: {error}")

    for drone_id, state in swarm.states().items():
        print(f"{drone_id}: {state.flight.name}, battery {state.readings.battery_v} V")
