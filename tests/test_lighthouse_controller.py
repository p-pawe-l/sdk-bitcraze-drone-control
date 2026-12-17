from unittest.mock import Mock, patch

import pytest
from cflib.crazyflie.high_level_commander import HighLevelCommander

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.CflibLighthouseDroneController import (
    CflibLighthouseDroneController,
)
from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType
from sdk_bitcraze_drone_control.data_model.Position import Position


def test_stop_holds_absolute_position_and_resets_next_move_origin() -> None:
    """Interrupt a real PositionHlCommander wait without a radio or wall-clock delays.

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
    commander = Mock(spec=HighLevelCommander)
    link.cf.high_level_commander = commander
    current = Position(0.0, -1.0, 0.5)

    with (
        patch.object(controller, "get_position", return_value=current),
        patch("cflib.positioning.position_hl_commander.time.sleep") as sleep,
    ):
        controller.takeoff(0.5)
        sleep.side_effect = lambda _: controller.stop()
        controller.goto(Position(3.0, -1.0, 0.5))
        commander.go_to.assert_called_with(0.0, -1.0, 0.5, yaw=0.0, duration_s=1.0, relative=False)

        sleep.side_effect = None
        commander.go_to.reset_mock()
        controller.goto(current)
        commander.go_to.assert_not_called()
        controller.land()
        with pytest.raises(RuntimeError, match="not flying"):
            controller.stop()
