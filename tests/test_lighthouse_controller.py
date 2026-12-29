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


def test_lighthouse_flight_preserves_heading_and_holds_on_stop() -> None:
    """Check heading and trajectory timing through a flight without radio hardware.

    Args:
        None.

    Returns:
        None.

    Raises:
        AssertionError: If the hold or the next trajectory uses the wrong position.
    """
    info = CflibDroneInfo("radio://0/80/2M", DeckType.LIGHTHOUSE)
    controller = CflibLighthouseDroneController(info, LighthouseConfig(flight_speed_m_s=0.5))
    link = Mock()
    controller._scf = link
    commander = create_autospec(HighLevelCommander, instance=True)
    link.cf.high_level_commander = commander
    readings = SensorReadings(0.0, Position(0.0, -1.0, 0.0), 170.0, 4.0, {})

    with (
        patch.object(controller, "get_readings", return_value=readings),
        patch.object(controller._command_wait, "wait") as wait,
    ):
        controller.takeoff(0.5)
        commander.takeoff.assert_called_once_with(0.5, 1.0, yaw=None)
        readings.position = Position(0.0, -1.0, 0.5)
        controller.rotate(-100.0)
        heading = math.radians(-100.0)
        commander.go_to.assert_called_with(0.0, -1.0, 0.5, yaw=heading, duration_s=2.0)
        wait.assert_called_with(2.0)

        controller.goto(Position(1.5, -1.0, 0.5))
        commander.go_to.assert_called_with(1.5, -1.0, 0.5, yaw=heading, duration_s=3.0)

    readings.yaw = 45.0
    with patch("sdk_bitcraze_drone_control.cflib_backend.FlightCommandWait.time.sleep") as sleep:
        sleep.side_effect = lambda _: controller.stop()
        with patch.object(controller, "get_readings", return_value=readings):
            controller.rotate(90.0)
        sleep.assert_called_once()
        commander.go_to.assert_called_with(0.0, -1.0, 0.5, yaw=math.pi / 4, duration_s=1.0)
        commander.stop.assert_not_called()
    with (
        patch.object(controller, "get_readings", return_value=readings),
        patch.object(controller._command_wait, "wait") as wait,
    ):
        controller.goto(Position(1.0, -1.0, 0.5))
        commander.go_to.assert_called_with(1.0, -1.0, 0.5, yaw=math.pi / 4, duration_s=2.0)
        controller.set_config(LighthouseConfig(flight_speed_m_s=0.25))
        controller.goto(Position(1.0, -1.0, 0.5))
        commander.go_to.assert_called_with(1.0, -1.0, 0.5, yaw=math.pi / 4, duration_s=4.0)
        controller.land()
        commander.land.assert_called_once_with(0.0, 2.0, yaw=None)
        wait.assert_called_with(2.5)
        commander.stop.assert_called_once_with()
        with pytest.raises(RuntimeError, match="not flying"):
            controller.stop()


def test_only_lazy_init_changes_the_firmware() -> None:
    """Check that lazy_init() sets its values and that prepare() leaves them alone.

    Args:
        None.

    Returns:
        None.

    Raises:
        AssertionError: If the wrong values are sent or prepare() sends any.
    """
    controller = CflibLighthouseDroneController(
        CflibDroneInfo("radio://0/80/2M", DeckType.LIGHTHOUSE)
    )
    with pytest.raises(ConnectionError):
        controller.lazy_init()

    link = Mock()
    controller._scf = link
    set_value = link.cf.param.set_value
    link.cf.param.get_value.return_value = "1"
    controller.lazy_init()
    assert set_value.mock_calls == [call("lighthouse.method", 0)]

    set_value.reset_mock()
    controller.lazy_init({"lighthouse.method": 1, "stabilizer.estimator": 2})
    assert set_value.mock_calls == [call("lighthouse.method", 1), call("stabilizer.estimator", 2)]

    set_value.reset_mock()
    readings = SensorReadings(0.0, Position(0.0, 0.0, 0.0), 0.0, 4.0, {})
    with (
        patch("sdk_bitcraze_drone_control.cflib_backend.CflibDroneController.time.sleep"),
        patch.object(controller, "get_readings", return_value=readings),
    ):
        assert controller.prepare()
    set_value.assert_not_called()


def test_prepare_arms_only_with_enough_battery() -> None:
    """Check the default and a configured battery limit, including the exact limit.

    Args:
        None.

    Returns:
        None.

    Raises:
        AssertionError: If a drone with a low battery is armed or a charged one refused.
    """
    controller = CflibLighthouseDroneController(
        CflibDroneInfo("radio://0/80/2M", DeckType.LIGHTHOUSE)
    )
    assert not controller.prepare()

    link = Mock()
    controller._scf = link
    link.cf.param.get_value.return_value = "1"
    arm = link.cf.supervisor.send_arming_request
    readings = SensorReadings(0.0, Position(0.0, 0.0, 0.0), 0.0, 3.52, {})
    with (
        patch("sdk_bitcraze_drone_control.cflib_backend.CflibDroneController.time.sleep"),
        patch.object(controller, "get_readings", return_value=readings),
    ):
        with pytest.raises(BatteryLevelError, match=r"ch80: .* = 3\.520 V, .* = 3\.600 V"):
            controller.prepare()
        arm.assert_not_called()

        readings.battery_v = 3.6
        assert controller.prepare()
        arm.assert_called_once_with(True)

        controller.set_config(LighthouseConfig(min_battery_v=3.8))
        with pytest.raises(BatteryLevelError):
            controller.prepare()
        arm.assert_called_once()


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


def test_prepare_does_not_arm_without_the_lighthouse_deck() -> None:
    """Check that prepare() reads the firmware's deck flag before arming.

    Args:
        None.

    Returns:
        None.

    Raises:
        AssertionError: If a drone without the deck is armed.
    """
    controller = CflibLighthouseDroneController(
        CflibDroneInfo("radio://0/80/2M", DeckType.LIGHTHOUSE)
    )
    link = Mock()
    controller._scf = link
    link.cf.param.get_value.return_value = "0"

    with pytest.raises(
        NoRequiredDeckException,
        match=r"^The firmware has not detected the LIGHTHOUSE decks: deck\.bcLighthouse4$",
    ):
        controller.prepare()
    link.cf.param.get_value.assert_called_once_with("deck.bcLighthouse4")
    link.cf.supervisor.send_arming_request.assert_not_called()


def test_lazy_init_skips_parameters_the_firmware_does_not_have(
    caplog: pytest.LogCaptureFixture,
) -> None:
    """Check that unknown names are reported and the other values are still set.

    Args:
        caplog: Captures the warnings.

    Returns:
        None.

    Raises:
        AssertionError: If an unknown name is sent, unreported or stops the rest.
    """
    controller = CflibLighthouseDroneController(
        CflibDroneInfo("radio://0/80/2M", DeckType.LIGHTHOUSE)
    )
    link = Mock()
    controller._scf = link
    link.cf.param.toc = Toc()
    link.cf.param.toc.toc = {"lighthouse": {"method": Mock()}}

    controller.lazy_init({"lighthouse.metod": 1, "nodot": 2, "lighthouse.method": 0})

    assert link.cf.param.set_value.mock_calls == [call("lighthouse.method", 0)]
    assert caplog.messages == [
        "ch80: dropped parameter = lighthouse.metod: no such firmware parameter",
        "ch80: dropped parameter = nodot: no such firmware parameter",
    ]
