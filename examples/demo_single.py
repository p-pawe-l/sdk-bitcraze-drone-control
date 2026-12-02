"""Demo: one drone takes off, flies out and back, and lands where it started.

Runs on simulated hardware: uv run python examples/demo_single.py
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
logger = MultiLogger(ConsoleLogger(), TextFileLogger("logs/demo_single.log"))

with SwarmSDK(factory, logger) as sdk:
    drone = sdk.connect(sdk.scan()[0])
    if not drone.prepare():
        raise SystemExit("Preflight check failed, not taking off")

    home = drone.state().readings.position
    drone.takeoff(height=0.5)
    show_until_done(drone)

    drone.goto(Position(home.x + 1.0, home.y, 0.5))
    show_until_done(drone)

    drone.goto(Position(home.x, home.y, 0.5))
    show_until_done(drone)

    drone.land()
    show_until_done(drone)
