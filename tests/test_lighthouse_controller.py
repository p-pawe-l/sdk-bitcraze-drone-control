import math
from unittest.mock import Mock, call, create_autospec, patch

import pytest
from cflib.crazyflie.high_level_commander import HighLevelCommander
from cflib.crazyflie.toc import Toc

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.CflibLighthouseDroneController import (
    CflibLighthouseDroneController,
)
from sdk_bitcraze_drone_control.cflib_backend.configs.LighthouseConfig import LighthouseConfig
from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType
from sdk_bitcraze_drone_control.cflib_backend.exceptions.BatteryLevelError import BatteryLevelError
from sdk_bitcraze_drone_control.cflib_backend.exceptions.NoRequiredDeckException import (
    NoRequiredDeckException,
)
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings

FLIGHT_SPEED_M_S = 0.5
TAKEOFF_YAW_DEG = 170.0
HOVER_POSITION = Position(0.0, -1.0, 0.5)


@pytest.fixture
def readings() -> SensorReadings:
    """Telemetry of a drone standing on the floor; tests move it by changing the fields.

    Args:
        None.

    Returns:
        Readings at (0, -1, 0) facing 170 degrees with a charged battery.

    Raises:
        None.
    """
    return SensorReadings(0.0, Position(0.0, -1.0, 0.0), TAKEOFF_YAW_DEG, 4.0, {})


@pytest.fixture
def commander() -> Mock:
    """Stand in for the firmware trajectory interface.

    Args:
        None.

    Returns:
        A mock with the methods of HighLevelCommander.

    Raises:
        None.
    """
    return create_autospec(HighLevelCommander, instance=True)


@pytest.fixture
def link(commander: Mock) -> Mock:
    """Stand in for the radio link to a drone whose firmware detected every deck.

    Args:
        commander: The trajectory interface the link's drone offers.

    Returns:
        A mock link; its cf.param records the firmware parameters set.

    Raises:
        None.
    """
    link = Mock()
    link.cf.high_level_commander = commander
    link.cf.param.get_value.return_value = "1"
    return link


@pytest.fixture
def disconnected_controller() -> CflibLighthouseDroneController:
    """Create a controller that has no link to its drone.

    Args:
        None.

    Returns:
        A controller flying at FLIGHT_SPEED_M_S once connected.

    Raises:
        None.
    """
    info = CflibDroneInfo("radio://0/80/2M", DeckType.LIGHTHOUSE)
    return CflibLighthouseDroneController(info, LighthouseConfig(flight_speed_m_s=FLIGHT_SPEED_M_S))


@pytest.fixture
def controller(
    monkeypatch: pytest.MonkeyPatch,
    disconnected_controller: CflibLighthouseDroneController,
    readings: SensorReadings,
    link: Mock,
) -> CflibLighthouseDroneController:
    """Connect a controller through a replaced radio link and telemetry.

    Args:
        monkeypatch: Replaces get_readings for the test only.
        disconnected_controller: The controller to connect.
        readings: The telemetry get_readings returns.
        link: The radio link the controller talks through.

    Returns:
        The controller, connected and still on the floor.

    Raises:
        None.
    """
    disconnected_controller._scf = link
    monkeypatch.setattr(disconnected_controller, "get_readings", Mock(return_value=readings))
    return disconnected_controller


def take_off_to_hover(controller: CflibLighthouseDroneController, readings: SensorReadings) -> None:
    """Take off without waiting and move the telemetry to HOVER_POSITION.

    Args:
        controller: The controller to take off with.
        readings: The telemetry that then reports the hover position.

    Returns:
        None.

    Raises:
        None.
    """
    with patch.object(controller._command_wait, "wait"):
        controller.takeoff(HOVER_POSITION.z)
    readings.position = HOVER_POSITION


def test_takeoff_climbs_at_the_flight_speed_without_turning(
    controller: CflibLighthouseDroneController, commander: Mock
) -> None:
    """Check the height, duration and heading sent to the firmware on takeoff.

    Args:
        controller: A connected controller on the floor.
        commander: Records the trajectory sent.

    Returns:
        None.

    Raises:
        AssertionError: If the takeoff trajectory is wrong.
    """
    target_height_m = 1.5

    with patch.object(controller._command_wait, "wait") as wait:
        controller.takeoff(target_height_m)

    commander.takeoff.assert_called_once_with(target_height_m, 3.0, yaw=None)
    wait.assert_called_once_with(3.0)


def test_goto_keeps_the_heading_from_takeoff(
    controller: CflibLighthouseDroneController, readings: SensorReadings, commander: Mock
) -> None:
    """Check that goto flies at the flight speed and keeps the takeoff heading.

    Args:
        controller: A connected controller on the floor.
        readings: The telemetry the controller reads.
        commander: Records the trajectory sent.

    Returns:
        None.

    Raises:
        AssertionError: If the waypoint, heading or duration is wrong.
    """
    take_off_to_hover(controller, readings)

    with patch.object(controller._command_wait, "wait") as wait:
        controller.goto(Position(1.5, -1.0, 0.5))

    heading = math.radians(TAKEOFF_YAW_DEG)
    commander.go_to.assert_called_once_with(1.5, -1.0, 0.5, yaw=heading, duration_s=3.0)
    wait.assert_called_once_with(3.0)


def test_rotate_turns_in_place_the_short_way(
    controller: CflibLighthouseDroneController, readings: SensorReadings, commander: Mock
) -> None:
    """Check that rotate holds the position and times the shorter turn.

    Args:
        controller: A connected controller on the floor.
        readings: The telemetry the controller reads.
        commander: Records the trajectory sent.

    Returns:
        None.

    Raises:
        AssertionError: If the turn moves the drone or is timed for the long way round.
    """
    take_off_to_hover(controller, readings)

    with patch.object(controller._command_wait, "wait") as wait:
        controller.rotate(-100.0)

    heading = math.radians(-100.0)
    commander.go_to.assert_called_once_with(0.0, -1.0, 0.5, yaw=heading, duration_s=2.0)
    wait.assert_called_once_with(2.0)


def test_stop_ends_the_wait_after_one_sleep_and_holds_in_place(
    controller: CflibLighthouseDroneController, readings: SensorReadings, commander: Mock
) -> None:
    """Check that stop during a command ends its wait and hovers at the measured pose.

    Args:
        controller: A connected controller on the floor.
        readings: The telemetry the controller reads.
        commander: Records the trajectories sent.

    Returns:
        None.

    Raises:
        AssertionError: If the wait goes on, the hold is wrong or the motors stop.
    """
    take_off_to_hover(controller, readings)
    readings.yaw = 45.0

    with patch("sdk_bitcraze_drone_control.cflib_backend.FlightCommandWait.time.sleep") as sleep:
        sleep.side_effect = lambda _seconds: controller.stop()
        controller.rotate(90.0)

    sleep.assert_called_once()
    commander.go_to.assert_called_with(0.0, -1.0, 0.5, yaw=math.pi / 4, duration_s=1.0)
    commander.stop.assert_not_called()


def test_goto_after_stop_keeps_the_heading_stop_held(
    controller: CflibLighthouseDroneController, readings: SensorReadings, commander: Mock
) -> None:
    """Check that the heading measured by stop becomes the heading of the next goto.

    Args:
        controller: A connected controller on the floor.
        readings: The telemetry the controller reads.
        commander: Records the trajectories sent.

    Returns:
        None.

    Raises:
        AssertionError: If goto returns to the heading from before the stop.
    """
    take_off_to_hover(controller, readings)
    readings.yaw = 45.0
    controller.stop()

    with patch.object(controller._command_wait, "wait"):
        controller.goto(Position(1.0, -1.0, 0.5))

    commander.go_to.assert_called_with(1.0, -1.0, 0.5, yaw=math.pi / 4, duration_s=2.0)


@pytest.mark.parametrize(
    ("flight_speed_m_s", "expected_duration_s"), [(0.5, 2.0), (0.25, 4.0), (2.0, 1.0)]
)
def test_set_config_changes_the_duration_of_the_next_goto(
    controller: CflibLighthouseDroneController,
    readings: SensorReadings,
    commander: Mock,
    flight_speed_m_s: float,
    expected_duration_s: float,
) -> None:
    """Check that a new config sets the speed of the next goto, down to min_duration_s.

    Args:
        controller: A connected controller on the floor.
        readings: The telemetry the controller reads.
        commander: Records the trajectory sent.
        flight_speed_m_s: The speed of the new config.
        expected_duration_s: The duration a 1 m goto must take at that speed.

    Returns:
        None.

    Raises:
        AssertionError: If goto ignores the new config.
    """
    take_off_to_hover(controller, readings)
    controller.set_config(LighthouseConfig(flight_speed_m_s=flight_speed_m_s))

    with patch.object(controller._command_wait, "wait"):
        controller.goto(Position(1.0, -1.0, 0.5))

    heading = math.radians(TAKEOFF_YAW_DEG)
    commander.go_to.assert_called_once_with(
        1.0, -1.0, 0.5, yaw=heading, duration_s=expected_duration_s
    )


def test_land_descends_then_stops_the_motors_after_the_margin(
    controller: CflibLighthouseDroneController, readings: SensorReadings, commander: Mock
) -> None:
    """Check the landing trajectory and that the motors stop only after its margin.

    Args:
        controller: A connected controller on the floor.
        readings: The telemetry the controller reads.
        commander: Records the trajectories sent.

    Returns:
        None.

    Raises:
        AssertionError: If the descent or the wait before stopping is wrong.
    """
    take_off_to_hover(controller, readings)

    with patch.object(controller._command_wait, "wait") as wait:
        controller.land()

    commander.land.assert_called_once_with(0.0, 1.0, yaw=None)
    wait.assert_called_once_with(1.5)
    commander.stop.assert_called_once_with()


def test_stop_after_landing_is_refused(
    controller: CflibLighthouseDroneController, readings: SensorReadings, commander: Mock
) -> None:
    """Check that stop raises once the drone has landed and sends nothing.

    Args:
        controller: A connected controller on the floor.
        readings: The telemetry the controller reads.
        commander: Records the trajectories sent.

    Returns:
        None.

    Raises:
        AssertionError: If stop is accepted or sends a hold to a landed drone.
    """
    take_off_to_hover(controller, readings)
    with patch.object(controller._command_wait, "wait"):
        controller.land()
    commander.go_to.reset_mock()

    with pytest.raises(RuntimeError, match="not flying"):
        controller.stop()

    commander.go_to.assert_not_called()


def test_lazy_init_without_a_connection_is_refused(
    disconnected_controller: CflibLighthouseDroneController,
) -> None:
    """Check that lazy_init() raises when no link to the drone is open.

    Args:
        disconnected_controller: A controller without a link.

    Returns:
        None.

    Raises:
        AssertionError: If lazy_init() does not raise ConnectionError.
    """
    with pytest.raises(ConnectionError):
        disconnected_controller.lazy_init()


def test_lazy_init_sets_the_crossing_beams_method_by_default(
    controller: CflibLighthouseDroneController, link: Mock
) -> None:
    """Check that lazy_init() without values sets lighthouse.method to crossing beams.

    Args:
        controller: A connected controller.
        link: Records the firmware parameters set.

    Returns:
        None.

    Raises:
        AssertionError: If any other value is set.
    """
    controller.lazy_init()

    assert link.cf.param.set_value.mock_calls == [call("lighthouse.method", 0)]


def test_lazy_init_sets_the_given_values_instead_of_the_defaults(
    controller: CflibLighthouseDroneController, link: Mock
) -> None:
    """Check that given values replace the defaults and are set in their order.

    Args:
        controller: A connected controller.
        link: Records the firmware parameters set.

    Returns:
        None.

    Raises:
        AssertionError: If the defaults are merged in or a value is missing.
    """
    controller.lazy_init({"lighthouse.method": 1, "stabilizer.estimator": 2})

    assert link.cf.param.set_value.mock_calls == [
        call("lighthouse.method", 1),
        call("stabilizer.estimator", 2),
    ]


def test_prepare_arms_without_changing_the_firmware(
    controller: CflibLighthouseDroneController, link: Mock
) -> None:
    """Check that prepare() arms the motors but leaves the firmware parameters to lazy_init().

    Args:
        controller: A connected controller with a charged battery and every deck.
        link: Records the firmware parameters set and the arming request.

    Returns:
        None.

    Raises:
        AssertionError: If prepare() fails, does not arm or sets a parameter.
    """
    with patch("sdk_bitcraze_drone_control.cflib_backend.CflibDroneController.time.sleep"):
        prepared = controller.prepare()

    assert prepared
    link.cf.supervisor.send_arming_request.assert_called_once_with(True)
    link.cf.param.set_value.assert_not_called()


def test_prepare_without_a_connection_returns_false(
    disconnected_controller: CflibLighthouseDroneController,
) -> None:
    """Check that prepare() reports a disconnected drone as not ready.

    Args:
        disconnected_controller: A controller without a link.

    Returns:
        None.

    Raises:
        AssertionError: If prepare() reports the drone as ready.
    """
    prepared = disconnected_controller.prepare()

    assert not prepared


def test_prepare_with_a_low_battery_raises_and_does_not_arm(
    controller: CflibLighthouseDroneController, readings: SensorReadings, link: Mock
) -> None:
    """Check that a battery below the default minimum refuses arming and says why.

    Args:
        controller: A connected controller with the default 3.6 V minimum.
        readings: The telemetry the controller reads.
        link: Records the arming request.

    Returns:
        None.

    Raises:
        AssertionError: If prepare() does not raise or arms the motors.
    """
    readings.battery_v = 3.52

    with pytest.raises(BatteryLevelError, match=r"ch80: .* = 3\.520 V, .* = 3\.600 V"):
        controller.prepare()

    link.cf.supervisor.send_arming_request.assert_not_called()


def test_prepare_with_the_battery_at_the_minimum_arms(
    controller: CflibLighthouseDroneController, readings: SensorReadings, link: Mock
) -> None:
    """Check that a battery exactly at the default minimum is enough to arm.

    Args:
        controller: A connected controller with the default 3.6 V minimum.
        readings: The telemetry the controller reads.
        link: Records the arming request.

    Returns:
        None.

    Raises:
        AssertionError: If prepare() refuses the drone or does not arm it.
    """
    readings.battery_v = 3.6

    with patch("sdk_bitcraze_drone_control.cflib_backend.CflibDroneController.time.sleep"):
        prepared = controller.prepare()

    assert prepared
    link.cf.supervisor.send_arming_request.assert_called_once_with(True)


def test_prepare_with_a_raised_minimum_refuses_a_battery_that_was_enough(
    controller: CflibLighthouseDroneController, readings: SensorReadings, link: Mock
) -> None:
    """Check that set_config() with a higher minimum refuses a battery the default accepts.

    Args:
        controller: A connected controller with the default 3.6 V minimum.
        readings: The telemetry the controller reads.
        link: Records the arming request.

    Returns:
        None.

    Raises:
        AssertionError: If prepare() ignores the new minimum or arms the motors.
    """
    readings.battery_v = 3.6
    controller.set_config(LighthouseConfig(min_battery_v=3.8))

    with pytest.raises(BatteryLevelError, match=r"= 3\.600 V, .* = 3\.800 V"):
        controller.prepare()

    link.cf.supervisor.send_arming_request.assert_not_called()


@pytest.mark.parametrize("speed", [0.0, -0.3, math.nan, math.inf])
def test_config_rejects_unusable_speeds(speed: float) -> None:
    """Check that a bad speed fails before it can reach a trajectory.

    Args:
        speed: Speed no trajectory can be planned with.

    Returns:
        None.

    Raises:
        AssertionError: If the config accepts the speed.
    """
    with pytest.raises(ValueError, match="flight_speed_m_s"):
        LighthouseConfig(flight_speed_m_s=speed)


def test_prepare_does_not_arm_without_the_lighthouse_deck(
    controller: CflibLighthouseDroneController, link: Mock
) -> None:
    """Check that prepare() reads the firmware's deck flag before arming.

    Args:
        controller: A connected controller.
        link: Reports the deck as missing and records the arming request.

    Returns:
        None.

    Raises:
        AssertionError: If a drone without the deck is armed.
    """
    link.cf.param.get_value.return_value = "0"

    with pytest.raises(
        NoRequiredDeckException,
        match=r"^The firmware has not detected the LIGHTHOUSE decks: deck\.bcLighthouse4$",
    ):
        controller.prepare()

    link.cf.param.get_value.assert_called_once_with("deck.bcLighthouse4")
    link.cf.supervisor.send_arming_request.assert_not_called()


def test_lazy_init_skips_parameters_the_firmware_does_not_have(
    controller: CflibLighthouseDroneController, link: Mock, caplog: pytest.LogCaptureFixture
) -> None:
    """Check that unknown names are reported and the other values are still set.

    Args:
        controller: A connected controller.
        link: Holds the firmware's parameter table and records the values set.
        caplog: Captures the warnings.

    Returns:
        None.

    Raises:
        AssertionError: If an unknown name is sent, unreported or stops the rest.
    """
    link.cf.param.toc = Toc()
    link.cf.param.toc.toc = {"lighthouse": {"method": Mock()}}

    controller.lazy_init({"lighthouse.metod": 1, "nodot": 2, "lighthouse.method": 0})

    assert link.cf.param.set_value.mock_calls == [call("lighthouse.method", 0)]
    assert caplog.messages == [
        "ch80: dropped parameter = lighthouse.metod: no such firmware parameter",
        "ch80: dropped parameter = nodot: no such firmware parameter",
    ]
