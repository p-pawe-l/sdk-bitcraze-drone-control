"""SwarmSDK connection lifecycle tests on the mock backend."""

from unittest.mock import Mock

import pytest

from sdk_bitcraze_drone_control import Drone, MockDroneFactory, Position, SwarmSDK
from sdk_bitcraze_drone_control.data_model.FlightState import FlightState
from sdk_bitcraze_drone_control.mock_drone_backend.MockDroneController import MockDroneController

NO_DELAY = (0.0, 0.0)


def create_factory_with_two_drones() -> MockDroneFactory:
    """Create a factory with two fast simulated drones, d1 and d2.

    Returns:
        The factory.
    """
    factory = MockDroneFactory(
        speed=20.0, connection_delay_range=NO_DELAY, disconnect_delay_range=NO_DELAY
    )
    factory.add_drone("d1", Position(0.0, 0.0, 0.0))
    factory.add_drone("d2", Position(1.0, 0.0, 0.0))
    return factory


def connect_flying_drones(sdk: SwarmSDK) -> list[Drone]:
    """Connect every scanned drone and wait until all of them hover.

    Args:
        sdk: The SDK to connect the drones with.

    Returns:
        The flying drones in scan order.
    """
    drones = [sdk.connect(info) for info in sdk.scan()]
    for drone in drones:
        assert drone.prepare()
        drone.takeoff(height=0.1)
        drone.wait()
    return drones


def logged_events(logger: Mock, drone_id: str) -> list[str]:
    """List the names of the events logged for one drone.

    Args:
        logger: The mock logger passed to the SDK.
        drone_id: The drone whose events to return.

    Returns:
        The event names, oldest first.
    """
    return [
        event
        for logged_id, event, _ in (call.args for call in logger.log.call_args_list)
        if logged_id == drone_id
    ]


def test_disconnect_lands_only_the_given_drone() -> None:
    """Check that releasing one drone leaves the other one flying."""
    logger = Mock()
    with SwarmSDK(create_factory_with_two_drones(), logger) as sdk:
        released, other = connect_flying_drones(sdk)

        sdk.disconnect(released)

        assert released.state().flight is FlightState.LANDED
        assert not released.state().connected
        assert logged_events(logger, "d1")[-3:] == ["land", "done", "disconnected"]
        assert other.state().flight is FlightState.FLYING
        assert other.state().connected
        assert "disconnected" not in logged_events(logger, "d2")


def test_released_drone_can_be_connected_again() -> None:
    """Check that a drone can return after a disconnect, for example with a new battery."""
    logger = Mock()
    with SwarmSDK(create_factory_with_two_drones(), logger) as sdk:
        info = sdk.scan()[0]
        sdk.disconnect(sdk.connect(info))

        reconnected = sdk.connect(info)

        assert reconnected.state().connected
        assert logged_events(logger, "d1") == ["connected", "disconnected", "connected"]


def test_close_does_not_disconnect_a_released_drone_again() -> None:
    """Check that closing the SDK skips drones released earlier."""
    logger = Mock()
    with SwarmSDK(create_factory_with_two_drones(), logger) as sdk:
        sdk.disconnect(sdk.connect(sdk.scan()[0]))

    assert logged_events(logger, "d1") == ["connected", "disconnected"]


def test_disconnecting_a_released_drone_is_refused() -> None:
    """Check that a second disconnect raises a clear error and does not reach the drone."""
    logger = Mock()
    with SwarmSDK(create_factory_with_two_drones(), logger) as sdk:
        drone = sdk.connect(sdk.scan()[0])
        sdk.disconnect(drone)

        with pytest.raises(ValueError, match="'d1' is not connected"):
            sdk.disconnect(drone)

    assert logged_events(logger, "d1") == ["connected", "disconnected"]


def test_drone_is_released_even_when_landing_fails(monkeypatch: pytest.MonkeyPatch) -> None:
    """Check that a landing error is raised but does not block a new connection.

    Args:
        monkeypatch: Replaces the landing command with a failing one.
    """
    logger = Mock()
    with SwarmSDK(create_factory_with_two_drones(), logger) as sdk:
        drone, _ = connect_flying_drones(sdk)
        monkeypatch.setattr(drone, "land", Mock(side_effect=RuntimeError("land failed")))

        with pytest.raises(RuntimeError, match="land failed"):
            sdk.disconnect(drone)

        assert not drone.state().connected
        assert sdk.connect(drone.info).state().connected
        assert logged_events(logger, "d1")[-2:] == ["disconnected", "connected"]


def test_failed_connection_is_logged_and_can_be_retried(monkeypatch: pytest.MonkeyPatch) -> None:
    """Check that a drone that did not answer is not treated as connected.

    Args:
        monkeypatch: Makes the first connection attempt time out.
    """
    logger = Mock()
    with SwarmSDK(create_factory_with_two_drones(), logger) as sdk:
        info = sdk.scan()[0]
        with monkeypatch.context() as patch:
            patch.setattr(MockDroneController, "connect", Mock(side_effect=TimeoutError("no link")))
            with pytest.raises(TimeoutError, match="no link"):
                sdk.connect(info)

        logger.log.assert_called_once_with(
            "d1", "error", {"command": "connect", "message": "no link"}
        )
        assert sdk.connect(info).state().connected
        assert logged_events(logger, "d1") == ["error", "connected"]


def test_close_lands_remaining_drones_when_one_fails(monkeypatch: pytest.MonkeyPatch) -> None:
    """Check that one landing error does not leave other drones in the air.

    Args:
        monkeypatch: Replaces the first drone's landing command with a failing one.
    """
    logger = Mock()
    sdk = SwarmSDK(create_factory_with_two_drones(), logger)
    failing, other = connect_flying_drones(sdk)
    monkeypatch.setattr(failing, "land", Mock(side_effect=RuntimeError("land failed")))

    with pytest.raises(RuntimeError, match="land failed"):
        sdk.close()

    assert not failing.state().connected
    assert other.state().flight is FlightState.LANDED
    assert not other.state().connected
    assert logged_events(logger, "d1")[-1] == "disconnected"
    assert logged_events(logger, "d2")[-3:] == ["land", "done", "disconnected"]
    logger.close.assert_called_once_with()


def test_error_in_the_with_block_still_lands_the_drones() -> None:
    """Check that a crash in the user's code brings every drone down."""
    logger = Mock()
    sdk = SwarmSDK(create_factory_with_two_drones(), logger)
    with pytest.raises(ZeroDivisionError), sdk:
        drones = connect_flying_drones(sdk)
        raise ZeroDivisionError

    for drone in drones:
        assert drone.state().flight is FlightState.LANDED
        assert not drone.state().connected
        assert logged_events(logger, drone.id)[-3:] == ["land", "done", "disconnected"]


def test_disconnect_by_id_disconnects_drone_that_is_present() -> None:
    logger = Mock()
    with SwarmSDK(create_factory_with_two_drones(), logger) as sdk:
        _ = connect_flying_drones(sdk)
        sdk.disconnect_by_id("d1")
        assert logged_events(logger, "d1")[-1] == "disconnected"
        assert sdk._drones[0].id == "d2" and len(sdk._drones) == 1


def test_disconnect_by_id_disconnects_drone_that_is_not_present() -> None:
    logger = Mock()
    with SwarmSDK(create_factory_with_two_drones(), logger) as sdk:
        _ = connect_flying_drones(sdk)
        with pytest.raises(ValueError, match="Drone 'd3' is not connected"):
            sdk.disconnect_by_id("d3")
