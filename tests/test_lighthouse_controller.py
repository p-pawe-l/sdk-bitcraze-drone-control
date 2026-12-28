import math
from unittest.mock import Mock, call, create_autospec, patch

import pytest
from cflib.crazyflie.high_level_commander import HighLevelCommander

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.CflibLighthouseDroneController import (
    CflibLighthouseDroneController,
)
from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType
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
    controller = CflibLighthouseDroneController(info)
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
        controller.land()
        commander.land.assert_called_once_with(0.0, 1.0, yaw=None)
        wait.assert_called_with(1.5)
        commander.stop.assert_called_once_with()
        with pytest.raises(RuntimeError, match="not flying"):
            controller.stop()


def test_lighthouse_firmware_is_configured_once_per_connection() -> None:
    """Check that prepare() sets the firmware up before arming, and again after a reconnect.

    Args:
        None.

    Returns:
        None.

    Raises:
        AssertionError: If connecting changes the firmware or prepare() repeats the setup.
    """
    module = "sdk_bitcraze_drone_control.cflib_backend.CflibDroneController"
    controller = CflibLighthouseDroneController(
        CflibDroneInfo("radio://0/80/2M", DeckType.LIGHTHOUSE)
    )
    assert not controller.prepare()

    with (
        patch(f"{module}.SyncCrazyflie") as sync_crazyflie,
        patch(f"{module}.Crazyflie"),
        patch(f"{module}.LogConfig"),
        patch(f"{module}.time.sleep"),
        patch.object(controller._first_packet, "wait", return_value=True),
    ):
        cf = sync_crazyflie.return_value.cf
        set_method = call.param.set_value("lighthouse.method", 0)
        arm = call.supervisor.send_arming_request(True)

        controller.connect(1.0)
        cf.param.set_value.assert_not_called()

        cf.reset_mock()
        assert controller.prepare()
        assert controller.prepare()
        assert cf.mock_calls == [set_method, arm, arm]

        controller.disconnect()
        controller.connect(1.0)
        cf.reset_mock()
        assert controller.prepare()
        assert cf.mock_calls == [set_method, arm]

        controller.disconnect()
        controller.connect(1.0)
        cf.reset_mock()
        controller.lazy_init({"lighthouse.method": 1, "stabilizer.estimator": 2})
        assert controller.prepare()
        assert cf.mock_calls == [
            call.param.set_value("lighthouse.method", 1),
            call.param.set_value("stabilizer.estimator", 2),
            arm,
        ]
