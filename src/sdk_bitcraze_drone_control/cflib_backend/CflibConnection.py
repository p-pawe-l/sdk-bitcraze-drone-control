from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType

DECK_PARAMETER_GROUP = "deck"
DECK_PARAMETERS = {
    "bcLighthouse4": DeckType.LIGHTHOUSE,
    "bcMultiranger": DeckType.LIDAR,
}


class CflibConnection:
    """One radio or USB link to one drone, and what the drone has on board.

    A connection knows nothing about flying: controllers send their commands through `cf`.
    """

    def __init__(self, uri: str) -> None:
        """Describe a link without opening it.

        Args:
            uri: Address of the drone, as found by the scanner.

        Returns:
            None.

        Raises:
            None.
        """
        self._link = SyncCrazyflie(uri, cf=Crazyflie(rw_cache="./cache"))

    @property
    def cf(self) -> Crazyflie:
        """Get the cflib interface of the drone.

        Args:
            None.

        Returns:
            The Crazyflie behind this link.

        Raises:
            None.
        """
        return self._link.cf

    def open(self) -> None:
        """Connect to the drone and block until its parameter and log tables arrive.

        Args:
            None.

        Returns:
            None.

        Raises:
            Exception: If cflib cannot reach the drone.
        """
        self._link.open_link()

    def close(self) -> None:
        """Close the link; closing it twice is harmless.

        Args:
            None.

        Returns:
            None.

        Raises:
            None.
        """
        self._link.close_link()

    def is_open(self) -> bool:
        """Check whether the drone is still connected.

        Args:
            None.

        Returns:
            False before open(), after close() and once the link is lost.

        Raises:
            None.
        """
        return self._link.is_link_open()

    def decks(self) -> set[DeckType]:
        """Ask the firmware which known decks it detected when the drone started.

        Args:
            None.

        Returns:
            Every known deck on the drone; empty when there is none.

        Raises:
            Exception: If the drone does not send its parameter values within cflib's limit.
        """
        param = self.cf.param
        return {
            deck
            for name, deck in DECK_PARAMETERS.items()
            if param.toc.get_element(DECK_PARAMETER_GROUP, name) is not None
            and int(param.get_value(f"{DECK_PARAMETER_GROUP}.{name}")) != 0
        }
