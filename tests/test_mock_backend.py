import threading
import time

import pytest

from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.mock_drone_backend.MockDroneController import MockDroneController
from sdk_bitcraze_drone_control.mock_drone_backend.MockDroneFactory import MockDroneFactory
from sdk_bitcraze_drone_control.mock_drone_backend.MockDroneInfo import MockDroneInfo

NO_DELAY = (0.0, 0.0)


@pytest.fixture
def factory() -> MockDroneFactory:
    return MockDroneFactory(
        speed=20.0, connection_delay_range=NO_DELAY, disconnect_delay_range=NO_DELAY
    )


def make_controller(speed: float, delay: tuple[float, float] = NO_DELAY) -> MockDroneController:
    info = MockDroneInfo("d1", Position(0.0, 0.0, 0.0))
    return MockDroneController(info, speed, delay, NO_DELAY)


def coords(position: Position) -> tuple[float, float, float]:
    return (position.x, position.y, position.z)


def ready_drone(factory: MockDroneFactory, battery_v: float = 4.1) -> MockDroneController:
    info = factory.add_drone("d1", Position(0.0, 0.0, 0.0), battery_v)
    controller = factory.create_controller(info)
    assert isinstance(controller, MockDroneController)
    controller.connect(timeout=1.0)
    return controller


def flying_drone(speed: float) -> MockDroneController:
    controller = make_controller(speed)
    controller.connect(timeout=1.0)
    controller.prepare()
    controller.takeoff(0.1)
    return controller


def wait_for(condition, timeout: float = 2.0) -> None:
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.005)


def wait_until_idle(controller: MockDroneController) -> None:
    wait_for(lambda: controller.pending_moves() == 0)


def test_scanner_returns_added_drones(factory):
    first = factory.add_drone("d1", Position(0.0, 0.0, 0.0))
    second = factory.add_drone("d2", Position(1.0, 0.0, 0.0))

    assert factory.create_scanner().scan() == [first, second]


def test_drone_ids_must_be_unique(factory):
    factory.add_drone("d1", Position(0.0, 0.0, 0.0))

    with pytest.raises(ValueError):
        factory.add_drone("d1", Position(1.0, 0.0, 0.0))


def test_factory_rejects_foreign_drone_info(factory):
    with pytest.raises(TypeError):
        factory.create_controller(object())  # type: ignore[arg-type]


def test_connect_and_disconnect(factory):
    controller = ready_drone(factory)
    assert controller.is_connected()

    controller.disconnect()
    assert not controller.is_connected()


def test_connect_waits_for_the_drone_to_answer():
    controller = make_controller(speed=1.0, delay=(0.1, 0.1))

    started = time.monotonic()
    controller.connect(timeout=5.0)

    assert 0.09 <= time.monotonic() - started < 1.0
    assert controller.commands == ["connect"]


def test_connect_times_out_when_the_drone_is_too_slow():
    controller = make_controller(speed=1.0, delay=(1.0, 1.0))

    with pytest.raises(TimeoutError):
        controller.connect(timeout=0.1)
    assert not controller.is_connected()


def test_preflight_check_needs_connection_and_battery(factory):
    info = factory.add_drone("d1", Position(0.0, 0.0, 0.0))
    controller = factory.create_controller(info)
    assert not controller.prepare()

    controller.connect(timeout=1.0)
    assert controller.prepare()

    low = factory.create_controller(factory.add_drone("d2", Position(0.0, 0.0, 0.0), 3.0))
    low.connect(timeout=1.0)
    assert not low.prepare()


def test_takeoff_is_refused_before_preflight_check(factory):
    controller = ready_drone(factory)

    with pytest.raises(RuntimeError):
        controller.takeoff(0.5)


def test_takeoff_move_and_land(factory):
    controller = ready_drone(factory)
    controller.prepare()

    controller.takeoff(0.5)
    assert coords(controller.get_position()) == (0.0, 0.0, 0.5)

    controller.goto(Position(1.0, 1.0, 0.5))
    wait_until_idle(controller)
    assert coords(controller.get_position()) == (1.0, 1.0, 0.5)

    controller.land()
    assert coords(controller.get_position()) == (1.0, 1.0, 0.0)
    assert controller.commands == ["connect", "prepare", "takeoff", "goto", "land"]


def test_goto_returns_before_the_move_is_done():
    controller = flying_drone(speed=1.0)

    controller.goto(Position(10.0, 0.0, 0.1))

    assert controller.get_position().x < 1.0
    assert controller.pending_moves() == 1
    controller.stop()


def test_queued_gotos_are_flown_in_order():
    controller = flying_drone(speed=10.0)
    path: list[Position] = []

    controller.goto(Position(1.0, 0.0, 0.1))
    controller.goto(Position(1.0, 1.0, 0.1))
    controller.goto(Position(0.0, 1.0, 0.1))
    while controller.pending_moves():
        path.append(controller.get_position())
        time.sleep(0.002)

    assert all(p.y == 0.0 or p.x == 1.0 or p.y == 1.0 for p in path)
    assert any(0.0 < p.y < 1.0 for p in path)
    assert coords(controller.get_position()) == (0.0, 1.0, 0.1)


def test_goto_is_refused_when_the_queue_is_full():
    info = MockDroneInfo("d1", Position(0.0, 0.0, 0.0))
    controller = MockDroneController(info, 20.0, NO_DELAY, NO_DELAY, max_queue_size=2)
    controller.connect(timeout=1.0)
    controller.prepare()
    controller.takeoff(0.1)
    controller.goto(Position(100.0, 0.0, 0.1))
    wait_for(lambda: controller.get_position().x > 0.0)

    controller.goto(Position(0.0, 0.0, 0.1))
    controller.goto(Position(1.0, 0.0, 0.1))
    with pytest.raises(RuntimeError, match="queued"):
        controller.goto(Position(2.0, 0.0, 0.1))
    controller.stop()


def test_stop_drops_the_queued_moves():
    controller = flying_drone(speed=1.0)
    controller.goto(Position(10.0, 0.0, 0.1))
    controller.goto(Position(10.0, 10.0, 0.1))
    time.sleep(0.05)

    controller.stop()
    wait_until_idle(controller)
    stopped_at = controller.get_position()
    time.sleep(0.1)

    assert controller.get_position() == stopped_at
    assert stopped_at.y == 0.0


def test_land_waits_for_the_queued_moves():
    controller = flying_drone(speed=20.0)

    controller.goto(Position(1.0, 0.0, 0.1))
    controller.goto(Position(1.0, 1.0, 0.1))
    controller.land()

    assert coords(controller.get_position()) == (1.0, 1.0, 0.0)
    with pytest.raises(RuntimeError):
        controller.goto(Position(0.0, 0.0, 0.1))


def test_goto_needs_a_flying_drone(factory):
    controller = ready_drone(factory)

    with pytest.raises(RuntimeError):
        controller.goto(Position(1.0, 0.0, 0.5))


def test_movement_takes_time():
    controller = make_controller(speed=5.0)
    controller.connect(timeout=1.0)
    controller.prepare()

    started = time.monotonic()
    controller.takeoff(0.5)

    assert time.monotonic() - started >= 0.09


def test_stop_interrupts_movement_from_another_thread():
    controller = make_controller(speed=0.5)
    controller.connect(timeout=1.0)
    controller.prepare()
    flight = threading.Thread(target=controller.takeoff, args=(10.0,))

    flight.start()
    time.sleep(0.1)
    controller.stop()
    flight.join(timeout=1.0)

    assert not flight.is_alive()
    stopped_at = controller.get_position().z
    assert 0.0 < stopped_at < 10.0
    time.sleep(0.1)
    assert controller.get_position().z == stopped_at


def test_hovering_does_not_count_as_flight_time():
    controller = make_controller(speed=1.0)
    controller.connect(timeout=1.0)
    controller.prepare()
    controller.takeoff(0.1)
    time.sleep(0.3)
    flight = threading.Thread(target=controller.goto, args=(Position(10.0, 0.0, 0.1),))

    flight.start()
    time.sleep(0.05)
    x = controller.get_position().x
    controller.stop()
    flight.join(timeout=1.0)

    assert x < 0.2


def test_readings_follow_the_simulated_flight(factory):
    controller = ready_drone(factory, battery_v=3.9)
    controller.prepare()
    controller.takeoff(0.5)
    controller.rotate(90.0)

    readings = controller.get_readings()

    assert coords(readings.position) == (0.0, 0.0, 0.5)
    assert readings.yaw == 90.0
    assert readings.battery_v == 3.9
    assert readings.ranges == {"down": 0.5}
    assert abs(readings.timestamp - time.time()) < 1.0
