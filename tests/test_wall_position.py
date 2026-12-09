import pytest

from sdk_bitcraze_drone_control.cflib_backend.Room import Room
from sdk_bitcraze_drone_control.cflib_backend.WallPosition import WallPosition

ROOM = Room(length=4.0, width=3.0)
NO_WALL = 32766  # mm, what the Multi-ranger reads with nothing in range


def packet(front: float, back: float, left: float, right: float) -> dict[str, float]:
    """Distances in metres, logged in mm like the drone does."""
    return {
        "range.front": round(front * 1000),
        "range.back": round(back * 1000),
        "range.left": round(left * 1000),
        "range.right": round(right * 1000),
    }


def started(x: float = 1.0, y: float = 1.0) -> WallPosition:
    """A drone standing at (x, y) facing +x, every wall in range."""
    walls = WallPosition(ROOM)
    walls.start_position([packet(ROOM.length - x, x, ROOM.width - y, y)] * 10)
    return walls


def test_both_walls_of_an_axis_give_the_same_position():
    # 1.0 m from the back wall, 3.0 m from the front one: x = 1.0 either way
    walls = WallPosition(ROOM)
    assert walls.start_position([packet(front=3.0, back=1.0, left=1.8, right=1.2)]) == (
        pytest.approx((1.0, 1.2))
    )


def test_start_position_averages_the_two_walls():
    walls = WallPosition(ROOM)
    # back says x = 2.00, front says x = 4.0 - 2.04 = 1.96
    x, _ = walls.start_position([packet(front=2.04, back=2.0, left=2.0, right=1.0)])
    assert x == pytest.approx(1.98)


def test_one_wall_per_axis_is_enough():
    walls = WallPosition(ROOM)
    data = packet(front=3.0, back=1.0, left=2.0, right=1.0)
    data["range.front"] = data["range.left"] = NO_WALL
    assert walls.start_position([data]) == pytest.approx((1.0, 1.0))


def test_start_position_needs_a_wall_on_each_axis():
    data = packet(front=3.0, back=1.0, left=2.0, right=1.0)
    data["range.left"] = data["range.right"] = NO_WALL
    with pytest.raises(ValueError, match="along y"):
        WallPosition(ROOM).start_position([data])


def test_walls_that_disagree_refuse_the_start():
    # x = 1.0 from the back, 4.0 - 2.5 = 1.5 from the front: turned, or something in the way
    with pytest.raises(ValueError, match="disagree on x"):
        WallPosition(ROOM).start_position([packet(front=2.5, back=1.0, left=2.0, right=1.0)])


def test_a_wall_seen_in_few_packets_is_ignored():
    seen = packet(front=3.0, back=1.0, left=2.0, right=1.0)
    unseen = dict(seen, **{"range.front": NO_WALL})
    seen["range.front"] = 1500  # would say x = 2.5 against the back wall's 1.0
    walls = WallPosition(ROOM)
    assert walls.start_position([seen] + [unseen] * 9) == pytest.approx((1.0, 1.0))


def test_no_readings_refuse_the_start():
    with pytest.raises(ValueError):
        WallPosition(ROOM).start_position([])


def test_update_follows_the_drone():
    walls = started(1.0, 1.0)
    assert walls.update(packet(front=2.9, back=1.1, left=1.95, right=1.05)) == pytest.approx(
        (1.1, 1.05)
    )


def test_a_single_jump_is_ignored_then_accepted():
    walls = started(1.0, 1.0)
    jumped = packet(front=3.0, back=1.0, left=2.0, right=1.0)
    jumped["range.front"] = 1000  # something passes in front: would say x = 3.0
    # the front reading is kept as before, so both walls still agree on x = 1.0
    assert walls.update(jumped)[0] == pytest.approx(1.0)
    # the same reading again is a real change: the walls now disagree, the one closer
    # to the last position wins
    assert walls.update(jumped)[0] == pytest.approx(1.0)


def test_a_wall_going_out_of_range_leaves_the_other():
    walls = started(1.0, 1.0)
    data = packet(front=2.8, back=1.2, left=2.0, right=1.0)
    data["range.front"] = NO_WALL
    assert walls.update(data) == pytest.approx((1.2, 1.0))


def test_update_without_any_wall_on_an_axis_gives_none():
    walls = started(1.0, 1.0)
    data = packet(front=3.0, back=1.0, left=2.0, right=1.0)
    data["range.left"] = data["range.right"] = NO_WALL
    assert walls.update(data) is None


def test_update_before_the_start_refuses_walls_that_disagree():
    walls = WallPosition(ROOM)
    assert walls.update(packet(front=2.5, back=1.0, left=2.0, right=1.0)) is None
