"""Demo: two drones fly the same circle with a 2-meter x-axis offset, using paths from PathPlanner.

Runs on simulated hardware: uv run python examples/demo_path_planner.py
"""
from unittest import async_case

from telemetry import show_until_done

from sdk_bitcraze_drone_control import (
    ConsoleLogger,
    MockDroneFactory,
    PathPlanner,
    Position,
    SwarmSDK,
)

HEIGHT_M = 0.5
RADIUS_M = 0.5
SPACING_M = 2.0
# The simulated drone queues at most 10 moves, so the whole loop has to fit in that.
CIRCLE_POINTS = 8

factory = MockDroneFactory()
# Each drone starts below the first waypoint of its own circle.
factory.add_drone("cf1", start=Position(RADIUS_M, 0.0, 0.0))
factory.add_drone("cf2", start=Position(RADIUS_M + SPACING_M, 0.0, 0.0))

circle = PathPlanner.circle(Position(0.0, 0.0, HEIGHT_M), radius=RADIUS_M, points=CIRCLE_POINTS, looped=True)

with SwarmSDK(factory, ConsoleLogger()) as sdk:
    swarm = sdk.connect_swarm(sdk.scan())
    ready = swarm.prepare()
    if not all(ready.values()):
        raise SystemExit(f"Preflight check failed: {ready}")

    swarm.takeoff(height=HEIGHT_M)
    show_until_done(*swarm.drones())

    swarm.follow({"cf1": circle, "cf2": PathPlanner.shift(circle, dx=SPACING_M, dy=0.0)})
    swarm.land()
    show_until_done(*swarm.drones())