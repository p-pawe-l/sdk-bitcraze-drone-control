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
    # Fast and instant to connect, to keep the tests quick.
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

    assert 0.09 <= time.monotonic() - started < 1.0  # the delay, not the whole timeout
    assert controller.commands == ["connect"]


def test_connect_times_out_when_the_drone_is_too_slow():
    controller = make_controller(speed=1.0, delay=(1.0, 1.0))

    with pytest.raises(TimeoutError):
        controller.connect(timeout=0.1)
    assert not controller.is_connected()


def test_preflight_check_needs_connection_and_battery(factory):
    info = factory.add_drone("d1", Position(0.0, 0.0, 0.0))
    controller = factory.create_controller(info)
    assert not controller.prepare()  # not connected yet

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
    assert coords(controller.get_position()) == (1.0, 1.0, 0.5)

    controller.land()
    assert coords(controller.get_position()) == (1.0, 1.0, 0.0)
    assert controller.commands == ["connect", "prepare", "takeoff", "goto", "land"]


def test_goto_needs_a_flying_drone(factory):
    controller = ready_drone(factory)

    with pytest.raises(RuntimeError):
        controller.goto(Position(1.0, 0.0, 0.5))


def test_movement_takes_time():
    controller = make_controller(speed=5.0)
    controller.connect(timeout=1.0)
    controller.prepare()

    started = time.monotonic()
    controller.takeoff(0.5)  # 0.5 m at 5 m/s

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
    assert controller.get_position().z == stopped_at  # hovers, does not drift on


def test_hovering_does_not_count_as_flight_time():
    controller = make_controller(speed=1.0)
    controller.connect(timeout=1.0)
    controller.prepare()
    controller.takeoff(0.1)
    time.sleep(0.3)  # hover at the target
    flight = threading.Thread(target=controller.goto, args=(Position(10.0, 0.0, 0.1),))

    flight.start()
    time.sleep(0.05)
    x = controller.get_position().x
    controller.stop()
    flight.join(timeout=1.0)

    assert x < 0.2  # about 0.05 m after 0.05 s, not 0.3 m more from the hover time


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
