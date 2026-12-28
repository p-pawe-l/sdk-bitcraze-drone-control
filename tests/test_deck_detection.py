from collections.abc import Iterator
from unittest.mock import Mock, patch

import pytest
from cflib.crazyflie.toc import Toc

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneFactory import CflibDroneFactory
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.CflibLighthouseDroneController import (
    CflibLighthouseDroneController,
)
from sdk_bitcraze_drone_control.cflib_backend.CflibSession import CflibSession
from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType
from sdk_bitcraze_drone_control.cflib_backend.exceptions.NoLighthouseDeckException import (
    NoLighthouseDeckException,
)
from sdk_bitcraze_drone_control.cflib_backend.exceptions.UnsupportedDeckException import (
    UnsupportedDeckException,
)

INFO = CflibDroneInfo("radio://0/80/2M")
FACTORY_MODULE = "sdk_bitcraze_drone_control.cflib_backend.CflibDroneFactory"
CONTROLLER_MODULE = "sdk_bitcraze_drone_control.cflib_backend.CflibDroneController"
SESSION_MODULE = "sdk_bitcraze_drone_control.cflib_backend.CflibSession"


@pytest.fixture
def session() -> Iterator[Mock]:
    """Replace the session the factory opens with one that needs no radio.

    Args:
        None.

    Yields:
        The session mock; set `decks.return_value` to choose the hardware.

    Raises:
        None.
    """
    with patch(f"{FACTORY_MODULE}.CflibSession") as session_class:
        yield session_class.return_value


@pytest.mark.parametrize(
    ("flags", "expected"),
    [
        ({"bcLighthouse4": "1", "bcMultiranger": "0"}, {DeckType.LIGHTHOUSE}),
        ({"bcLighthouse4": "0", "bcMultiranger": "1"}, {DeckType.LIDAR}),
        (
            {"bcLighthouse4": "1", "bcMultiranger": "1"},
            {DeckType.LIGHTHOUSE, DeckType.LIDAR},
        ),
        ({"bcLighthouse4": "0", "bcMultiranger": "0"}, set()),
        ({"bcLighthouse4": "1"}, {DeckType.LIGHTHOUSE}),
        ({}, set()),
    ],
)
def test_session_reads_the_decks_from_the_firmware(
    flags: dict[str, str], expected: set[DeckType]
) -> None:
    """Check every deck combination, including firmware without a deck's parameter.

    Args:
        flags: Deck parameters the firmware has, with their values.
        expected: Decks the session should report.

    Returns:
        None.

    Raises:
        AssertionError: If a deck is missed or invented.
    """
    with patch(f"{SESSION_MODULE}.SyncCrazyflie") as link_class:
        session = CflibSession(INFO.uri)
    param = link_class.return_value.cf.param
    param.toc = Toc()
    param.toc.toc = {"deck": {name: Mock() for name in flags}} if flags else {}
    param.get_value.side_effect = lambda name: flags[name.removeprefix("deck.")]

    assert session.decks() == expected


@pytest.mark.parametrize("decks", [{DeckType.LIGHTHOUSE}, {DeckType.LIGHTHOUSE, DeckType.LIDAR}])
def test_factory_flies_with_lighthouse_whenever_it_is_mounted(
    session: Mock, decks: set[DeckType]
) -> None:
    """Check that the controller reuses the session the decks were read from.

    Args:
        session: Session opened by the factory.
        decks: Decks on the drone.

    Returns:
        None.

    Raises:
        AssertionError: If another controller is chosen or the session is not kept open.
    """
    session.decks.return_value = decks

    with patch.object(CflibLighthouseDroneController, "start") as start:
        controller = CflibDroneFactory().connect(INFO, timeout=2.0)

    assert isinstance(controller, CflibLighthouseDroneController)
    assert controller._session is session
    session.open.assert_called_once_with()
    start.assert_called_once_with(2.0)
    session.close.assert_not_called()


@pytest.mark.parametrize(
    ("decks", "error"),
    [(set(), NoLighthouseDeckException), ({DeckType.LIDAR}, UnsupportedDeckException)],
)
def test_factory_closes_the_session_when_no_controller_fits(
    session: Mock, decks: set[DeckType], error: type[Exception]
) -> None:
    """Check that an unusable drone gives a clear error and frees the radio link.

    Args:
        session: Session opened by the factory.
        decks: Decks on the drone.
        error: Exception the caller should see.

    Returns:
        None.

    Raises:
        AssertionError: If the error differs or the session stays open.
    """
    session.decks.return_value = decks

    with pytest.raises(error, match="ch80"):
        CflibDroneFactory().connect(INFO, timeout=2.0)
    session.close.assert_called_once_with()


def test_factory_closes_the_session_when_telemetry_never_arrives(session: Mock) -> None:
    """Check that a silent drone times out without leaking its link.

    Args:
        session: Session opened by the factory.

    Returns:
        None.

    Raises:
        AssertionError: If the timeout is not reported or the session stays open.
    """
    session.decks.return_value = {DeckType.LIGHTHOUSE}

    with (
        patch(f"{CONTROLLER_MODULE}.LogConfig"),
        pytest.raises(TimeoutError, match="ch80"),
    ):
        CflibDroneFactory().connect(INFO, timeout=0.01)
    session.close.assert_called_once_with()


def test_disconnect_disarms_only_over_an_open_session() -> None:
    """Check that a lost link can still be cleaned up without sending commands.

    Args:
        None.

    Returns:
        None.

    Raises:
        AssertionError: If disarming is skipped on a live link or tried on a lost one.
    """
    session = Mock()
    controller = CflibLighthouseDroneController(INFO, session)
    arm = session.cf.supervisor.send_arming_request

    session.is_open.return_value = False
    controller.disconnect()
    arm.assert_not_called()

    session.is_open.return_value = True
    controller.disconnect()
    arm.assert_called_once_with(False)
    assert session.close.call_count == 2
