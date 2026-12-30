"""PathPlanner tests: pure geometry, plus one swarm flight on the mock backend."""

import math
from itertools import pairwise

import pytest

from sdk_bitcraze_drone_control import MockDroneFactory, PathPlanner, Position, SwarmSDK

START = Position(0.0, 0.0, 0.5)
NO_DELAY = (0.0, 0.0)


def coords(position: Position) -> tuple[float, float, float]:
    """Unpack a position so that pytest.approx can compare it.

    Args:
        position: Position in meters.

    Returns:
        The x, y and z coordinates in meters.

    Raises:
        None.
    """
    return (position.x, position.y, position.z)


def test_interpolate_spaces_waypoints_evenly_in_3d():
    path = PathPlanner.interpolate(START, Position(1.0, 2.0, 1.5), max_dist=1.3)

    assert [coords(p) for p in path] == [(0.5, 1.0, 1.0), (1.0, 2.0, 1.5)]


@pytest.mark.parametrize("max_dist", [0.07, 0.1, 0.3, 0.99])
def test_interpolate_never_exceeds_max_dist_and_ends_exactly(max_dist):
    end = Position(1.1, -0.7, 0.9)

    path = PathPlanner.interpolate(START, end, max_dist)

    assert path[-1] == end
    assert all(a.distance_to(b) <= max_dist + 1e-9 for a, b in pairwise([START, *path]))


@pytest.mark.parametrize("end", [START, Position(0.2, 0.0, 0.5), Position(1.0, 0.0, 0.5)])
def test_interpolate_returns_only_the_end_when_one_leg_is_enough(end):
    assert PathPlanner.interpolate(START, end, max_dist=1.0) == [end]


@pytest.mark.parametrize("max_dist", [0.0, -1.0, math.nan, math.inf])
def test_interpolate_rejects_an_invalid_max_dist(max_dist):
    with pytest.raises(ValueError, match="max_dist"):
        PathPlanner.interpolate(START, Position(1.0, 0.0, 0.5), max_dist)


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_interpolate_rejects_coordinates_that_are_not_finite(bad):
    with pytest.raises(ValueError, match="coordinates"):
        PathPlanner.interpolate(START, Position(bad, 0.0, 0.5), max_dist=1.0)


def test_interpolate_path_passes_through_every_point_once():
    corners = [START, Position(1.0, 0.0, 0.5), Position(1.0, 1.0, 0.5)]

    path = PathPlanner.interpolate_path(corners, max_dist=0.5)

    assert path == [
        START,
        Position(0.5, 0.0, 0.5),
        Position(1.0, 0.0, 0.5),
        Position(1.0, 0.5, 0.5),
        Position(1.0, 1.0, 0.5),
    ]


@pytest.mark.parametrize("path", [[], [START]])
def test_interpolate_path_needs_two_points(path):
    with pytest.raises(ValueError, match="at least 2"):
        PathPlanner.interpolate_path(path, max_dist=0.5)


def test_circle_runs_counterclockwise_from_the_x_axis():
    path = PathPlanner.circle(Position(1.0, 2.0, 0.5), radius=0.5, points=4)

    expected = [(1.5, 2.0, 0.5), (1.0, 2.5, 0.5), (0.5, 2.0, 0.5), (1.0, 1.5, 0.5)]
    assert [coords(p) for p in path] == [pytest.approx(point) for point in expected]


@pytest.mark.parametrize("radius", [0.0, -1.0, math.nan, math.inf])
def test_circle_rejects_an_invalid_radius(radius):
    with pytest.raises(ValueError, match="Radius"):
        PathPlanner.circle(START, radius, points=8)


def test_circle_needs_three_points():
    assert len(PathPlanner.circle(START, radius=1.0, points=3)) == 3
    with pytest.raises(ValueError, match="at least 3"):
        PathPlanner.circle(START, radius=1.0, points=2)


def test_shift_returns_a_moved_copy():
    path = [START, Position(1.0, 1.0, 0.8)]

    shifted = PathPlanner.shift(path, dx=1.0, dy=-2.0)

    assert shifted == [Position(1.0, -2.0, 0.5), Position(2.0, -1.0, 0.8)]
    assert path == [START, Position(1.0, 1.0, 0.8)]


def test_swarm_follows_planned_paths_in_formation():
    factory = MockDroneFactory(
        speed=20.0, connection_delay_range=NO_DELAY, disconnect_delay_range=NO_DELAY
    )
    factory.add_drone("cf1", Position(0.0, 0.0, 0.0))
    factory.add_drone("cf2", Position(2.0, 0.0, 0.0))
    path = PathPlanner.interpolate(START, Position(1.0, 1.0, 0.5), max_dist=0.5)

    with SwarmSDK(factory) as sdk:
        swarm = sdk.connect_swarm(sdk.scan())
        swarm.prepare()
        swarm.takeoff(0.5)
        swarm.follow({"cf1": path, "cf2": PathPlanner.shift(path, dx=2.0, dy=0.0)})
        swarm.land()
        swarm.wait()
        landed = {drone_id: s.readings.position for drone_id, s in swarm.states().items()}

    assert landed == {"cf1": Position(1.0, 1.0, 0.0), "cf2": Position(3.0, 1.0, 0.0)}
