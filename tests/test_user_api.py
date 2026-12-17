"""User API tests against a fake controller, independent of any real or mock backend."""

import threading
import time
from dataclasses import dataclass
from unittest.mock import patch

import pytest
from cflib.crtp.radiodriver import RadioDriver

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo
from sdk_bitcraze_drone_control.data_model.FlightState import FlightState
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings
from sdk_bitcraze_drone_control.user_api.Drone import Drone
from sdk_bitcraze_drone_control.user_api.Swarm import Swarm
from sdk_bitcraze_drone_control.user_api.SwarmSDK import SwarmSDK


@dataclass
class FakeInfo(DroneInfo):
    drone_id: str

    @property
    def id(self) -> str:
        return self.drone_id

    @property
    def name(self) -> str:
        return f"fake://{self.drone_id}"


class FakeController:
    """Moves instantly unless `gate` is set; then goto blocks until the gate opens."""

    def __init__(self, ready: bool = True, fail_on: str | None = None):
        self.calls: list[str] = []
        self.position = Position(0.0, 0.0, 0.0)
        self.ready = ready
        self.fail_on = fail_on
        self.connected = False
        self.gate: threading.Event | None = None
        self.barrier: threading.Barrier | None = None

    def _call(self, name: str) -> None:
        self.calls.append(name)
        if name == self.fail_on:
            raise RuntimeError(f"{name} failed")

    def connect(self, timeout: float) -> None:
        self._call("connect")
        self.connected = True

    def disconnect(self) -> None:
        self._call("disconnect")
        self.connected = False

    def is_connected(self) -> bool:
        return self.connected

    def prepare(self) -> bool:
        self._call("prepare")
        return self.ready

    def takeoff(self, height: float) -> None:
        self._call("takeoff")
        self.position = Position(self.position.x, self.position.y, height)

    def goto(self, position: Position) -> None:
        self._call("goto")
        if self.barrier is not None:
            self.barrier.wait(timeout=2.0)  # BrokenBarrierError unless drones move together
        if self.gate is not None:
            self.gate.wait(timeout=2.0)
        self.position = position

    def rotate(self, yaw: float) -> None:
        self._call("rotate")

    def land(self) -> None:
        self._call("land")
        self.position = Position(self.position.x, self.position.y, 0.0)

    def stop(self) -> None:
        self._call("stop")
        if self.gate is not None:
            self.gate.set()

    def get_position(self) -> Position:
        return self.position

    def get_readings(self) -> SensorReadings:
        return SensorReadings(time.time(), self.position, 0.0, 4.0, {})


class FakeScanner:
    def __init__(self, infos: list[DroneInfo]):
        self.infos = infos

    def scan(self) -> list[DroneInfo]:
        return self.infos


class FakeFactory:
    def __init__(self, *ids: str):
        self.infos: list[DroneInfo] = [FakeInfo(drone_id) for drone_id in ids]
        self.controllers: dict[str, FakeController] = {}

    def create_scanner(self) -> FakeScanner:
        return FakeScanner(self.infos)

    def create_controller(self, info: DroneInfo) -> FakeController:
        self.controllers[info.id] = FakeController()
        return self.controllers[info.id]


class ListLogger:
    def __init__(self):
        self.events: list[tuple[str, str, dict]] = []
        self.closed = False

    def log(self, drone: str, event: str, data: dict) -> None:
        self.events.append((drone, event, data))

    def close(self) -> None:
        self.closed = True

    def names(self, drone: str) -> list[str]:
        return [event for who, event, _ in self.events if who == drone]


def wait_until_moving_to_first_waypoint(controller: FakeController) -> None:
    deadline = time.monotonic() + 2.0
    while "goto" not in controller.calls:
        assert time.monotonic() < deadline, "drone never started moving"
        time.sleep(0.001)


def make_drone(controller: FakeController, logger: ListLogger | None = None) -> Drone:
    controller.connect(1.0)
    return Drone(FakeInfo("d1"), controller, logger)


def flying_drone(controller: FakeController, logger: ListLogger | None = None) -> Drone:
    drone = make_drone(controller, logger)
    assert drone.prepare()
    drone.takeoff(0.5)
    drone.wait()
    return drone


# --- SwarmSDK --------------------------------------------------------------------------


def test_sdk_scans_and_connects():
    factory = FakeFactory("d1", "d2")
    sdk = SwarmSDK(factory)

    infos = sdk.scan()
    drone = sdk.connect(infos[0])

    assert [info.id for info in infos] == ["d1", "d2"]
    assert drone.id == "d1"
    assert factory.controllers["d1"].connected


def test_sdk_refuses_to_connect_the_same_drone_twice():
    sdk = SwarmSDK(FakeFactory("d1"))
    info = sdk.scan()[0]
    sdk.connect(info)

    with pytest.raises(ValueError):
        sdk.connect(info)


def test_connect_swarm_needs_two_drones():
    sdk = SwarmSDK(FakeFactory("d1", "d2"))

    with pytest.raises(ValueError):
        sdk.connect_swarm(sdk.scan()[:1])
    assert len(sdk.connect_swarm(sdk.scan()).drones()) == 2


def test_closing_the_sdk_lands_flying_drones_and_closes_the_logger():
    factory = FakeFactory("d1", "d2")
    logger = ListLogger()

    with SwarmSDK(factory, logger) as sdk:
        swarm = sdk.connect_swarm(sdk.scan())
        swarm.prepare()
        swarm.takeoff(0.5)

    for controller in factory.controllers.values():
        assert controller.calls[-2:] == ["land", "disconnect"]
    assert logger.closed


# --- Drone -----------------------------------------------------------------------------


def test_takeoff_is_refused_without_preflight_check():
    drone = make_drone(FakeController())

    with pytest.raises(RuntimeError):
        drone.takeoff()


def test_takeoff_is_refused_when_preflight_check_fails():
    drone = make_drone(FakeController(ready=False))

    assert not drone.prepare()
    with pytest.raises(RuntimeError):
        drone.takeoff()


def test_goto_returns_before_the_move_is_done():
    controller = FakeController()
    drone = flying_drone(controller)
    controller.gate = threading.Event()

    drone.goto(Position(1.0, 0.0, 0.5))
    assert drone.is_moving()

    controller.gate.set()
    drone.wait()
    assert not drone.is_moving()
    assert drone.state().readings.position == Position(1.0, 0.0, 0.5)


def test_commands_run_one_after_another():
    controller = FakeController()
    drone = flying_drone(controller)

    drone.goto(Position(1.0, 0.0, 0.5))
    drone.rotate(90.0)
    drone.land()
    drone.wait()

    assert controller.calls[-3:] == ["goto", "rotate", "land"]
    assert drone.state().flight is FlightState.LANDED


def test_error_in_background_is_raised_by_wait():
    controller = FakeController(fail_on="goto")
    drone = flying_drone(controller)

    drone.goto(Position(1.0, 0.0, 0.5))

    with pytest.raises(RuntimeError, match="goto failed"):
        drone.wait()
    assert drone.state().flight is FlightState.ERROR


def test_stop_interrupts_the_current_move():
    controller = FakeController()
    drone = flying_drone(controller)
    controller.gate = threading.Event()

    drone.follow([Position(1.0, 0.0, 0.5), Position(2.0, 0.0, 0.5)])
    wait_until_moving_to_first_waypoint(controller)
    drone.stop()

    assert not drone.is_moving()
    assert controller.calls.count("goto") == 1  # the second waypoint is dropped


def test_update_path_replaces_remaining_waypoints():
    controller = FakeController()
    drone = flying_drone(controller)
    controller.gate = threading.Event()

    drone.follow([Position(1.0, 0.0, 0.5), Position(2.0, 0.0, 0.5)])
    wait_until_moving_to_first_waypoint(controller)
    drone.update_path([Position(0.0, 1.0, 0.5)])
    controller.gate.set()
    drone.wait()

    assert controller.calls.count("goto") == 2
    assert controller.position == Position(0.0, 1.0, 0.5)


def test_update_path_is_refused_unless_following_a_path():
    controller = FakeController()
    drone = make_drone(controller)
    drone.prepare()

    with pytest.raises(RuntimeError):
        drone.update_path([Position(1.0, 0.0, 0.5)])  # not flying yet

    drone.takeoff(0.5)
    drone.wait()
    with pytest.raises(RuntimeError):
        drone.update_path([Position(1.0, 0.0, 0.5)])  # flying, but not following a path
    assert "goto" not in controller.calls


def test_drone_logs_its_flight():
    logger = ListLogger()
    drone = flying_drone(FakeController(), logger)

    drone.goto(Position(1.0, 0.0, 0.5))
    drone.land()
    drone.disconnect()

    assert logger.names("d1") == [
        "connected",
        "prepare",
        "takeoff",
        "done",
        "goto",
        "done",
        "land",
        "done",
        "disconnected",
    ]
    goto_done = [
        data for _, event, data in logger.events if event == "done" and data["command"] == "goto"
    ]
    assert goto_done == [{"command": "goto", "position": Position(1.0, 0.0, 0.5)}]


def test_refused_takeoff_is_logged():
    logger = ListLogger()
    drone = make_drone(FakeController(), logger)

    with pytest.raises(RuntimeError):
        drone.takeoff()

    assert logger.events[-1] == ("d1", "refused", {"command": "takeoff", "flight": "IDLE"})


# --- Swarm -----------------------------------------------------------------------------


def make_swarm(*controllers: FakeController) -> Swarm:
    drones = []
    for number, controller in enumerate(controllers, start=1):
        controller.connect(1.0)
        drones.append(Drone(FakeInfo(f"d{number}"), controller, None))
    return Swarm(drones)


def test_swarm_drones_move_at_the_same_time():
    first, second = FakeController(), FakeController()
    swarm = make_swarm(first, second)
    swarm.prepare()
    swarm.takeoff(0.5)
    swarm.wait()
    first.barrier = second.barrier = threading.Barrier(2)

    # Each goto only finishes once both drones are moving.
    swarm.goto({"d1": Position(1.0, 0.0, 0.5), "d2": Position(-1.0, 0.0, 0.5)})
    swarm.wait()

    assert first.position == Position(1.0, 0.0, 0.5)
    assert second.position == Position(-1.0, 0.0, 0.5)


def test_swarm_takeoff_is_all_or_nothing():
    ready, not_ready = FakeController(), FakeController(ready=False)
    swarm = make_swarm(ready, not_ready)
    assert swarm.prepare() == {"d1": True, "d2": False}

    with pytest.raises(RuntimeError, match="d2"):
        swarm.takeoff(0.5)
    assert "takeoff" not in ready.calls


def test_swarm_rejects_unknown_drones_without_moving_any():
    first, second = FakeController(), FakeController()
    swarm = make_swarm(first, second)
    swarm.prepare()
    swarm.takeoff(0.5)
    swarm.wait()

    with pytest.raises(KeyError):
        swarm.goto({"d1": Position(1.0, 0.0, 0.5), "d9": Position(0.0, 0.0, 0.5)})
    swarm.wait()

    for controller in (first, second):
        assert "goto" not in controller.calls
        assert controller.position == Position(0.0, 0.0, 0.5)


def test_swarm_reports_every_drone_separately():
    swarm = make_swarm(FakeController(), FakeController(ready=False))
    swarm.prepare()

    states = swarm.states()

    assert states["d1"].flight is FlightState.READY
    assert states["d2"].flight is FlightState.IDLE


def test_swarm_radio_profile_preserves_address_and_explicit_limit() -> None:
    """Verify that cflib can parse paced links without changing individual connections.

    Args:
        None.

    Returns:
        None.

    Raises:
        AssertionError: If parsing changes the address or discards an explicit limit.
    """
    info = CflibDroneInfo("radio://0/80/2M/E7E7E7E701", DeckType.LIGHTHOUSE)
    original = RadioDriver.parse_uri(info.uri)
    paced = RadioDriver.parse_uri(info.for_swarm().uri)
    assert paced[:-1] == original[:-1]
    assert paced[-1] == 100
    assert RadioDriver.parse_uri(info.uri)[-1] is None
    custom = CflibDroneInfo(f"{info.uri}?rate_limit=70", DeckType.LIGHTHOUSE)
    assert RadioDriver.parse_uri(custom.for_swarm().uri)[-1] == 70


def test_swarm_connection_rolls_back_only_new_members() -> None:
    """Keep an existing link alive when a later swarm connection times out.

    Args:
        None.

    Returns:
        None.

    Raises:
        AssertionError: If an unrelated link closes or a partial group remains.
    """
    factory = FakeFactory("existing", "first", "second")
    with SwarmSDK(factory) as sdk:
        existing, first, second = sdk.scan()
        sdk.connect(existing)
        with (
            patch.object(FakeController, "connect", side_effect=[None, TimeoutError()]),
            pytest.raises(TimeoutError),
        ):
            sdk.connect_swarm([first, second])
        assert factory.controllers["existing"].connected
        assert factory.controllers["first"].calls == ["disconnect"]
        sdk.connect_swarm([first, second])


def test_swarm_blocks_stale_motion_but_still_lands() -> None:
    """Refuse the entire move when one member stops receiving telemetry.

    Args:
        None.

    Returns:
        None.

    Raises:
        AssertionError: If any drone moves or landing is skipped.
    """
    first, second = FakeController(), FakeController()
    swarm = make_swarm(first, second)
    swarm.prepare()
    swarm.takeoff(0.5)
    swarm.wait()
    stale = second.get_readings()
    stale.timestamp -= 5.0
    with patch.object(second, "get_readings", return_value=stale):
        with pytest.raises(RuntimeError, match="d2: stale telemetry"):
            swarm.rotate({"d1": 90.0, "d2": 90.0})
        swarm.land()
        swarm.wait()
    for controller in (first, second):
        assert "rotate" not in controller.calls
        assert "land" in controller.calls


def test_swarm_stop_reaches_other_members_after_failure() -> None:
    """Attempt a hold on the second drone even if the first link fails.

    Args:
        None.

    Returns:
        None.

    Raises:
        AssertionError: If the error is swallowed or the second drone is skipped.
    """
    first, second = FakeController(fail_on="stop"), FakeController()
    swarm = make_swarm(first, second)
    with pytest.raises(RuntimeError, match="stop failed"):
        swarm.stop()
    assert "stop" in second.calls
