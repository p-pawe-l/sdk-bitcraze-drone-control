from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.backend.DroneFactory import DroneFactory
from sdk_bitcraze_drone_control.backend.Scanner import Scanner
from sdk_bitcraze_drone_control.cflib_backend.CflibConnection import CflibConnection
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneController import CflibDroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.CflibLighthouseDroneController import (
    CflibLighthouseDroneController,
)
from sdk_bitcraze_drone_control.cflib_backend.CflibScanner import CflibScanner
from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType
from sdk_bitcraze_drone_control.cflib_backend.exceptions.NoLighthouseDeckException import (
    NoLighthouseDeckException,
)
from sdk_bitcraze_drone_control.cflib_backend.exceptions.UnsupportedDeckException import (
    UnsupportedDeckException,
)
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo


class CflibDroneFactory(DroneFactory):
    def create_scanner(self) -> Scanner:
        return CflibScanner()

    def connect(self, info: DroneInfo, timeout: float) -> DroneController:
        """Open a connection, ask the drone for its decks and start the matching controller.

        Args:
            info: Drone found by CflibScanner.
            timeout: Seconds to wait for the first telemetry packet.

        Returns:
            A connected controller that owns the connection.

        Raises:
            TypeError: If the info comes from another backend.
            NoLighthouseDeckException: If the drone has no known deck.
            UnsupportedDeckException: If no controller can fly with the drone's deck.
            TimeoutError: If no telemetry arrives in time.
        """
        if not isinstance(info, CflibDroneInfo):
            raise TypeError("CflibDroneFactory requires CflibDroneInfo")
        connection = CflibConnection(info.uri)
        connection.open()
        try:
            controller = self._create_controller(info, connection)
            controller.start(timeout)
        except BaseException:
            connection.close()
            raise
        return controller

    def _create_controller(
        self, info: CflibDroneInfo, connection: CflibConnection
    ) -> CflibDroneController:
        """Choose the controller for the decks on the drone, preferring Lighthouse.

        Args:
            info: Address of the drone.
            connection: Open link to the drone.

        Returns:
            A controller without telemetry yet.

        Raises:
            NoLighthouseDeckException: If the drone has no known deck.
            UnsupportedDeckException: If only a Multi-ranger deck was detected.
        """
        decks = connection.decks()
        if DeckType.LIGHTHOUSE in decks:
            return CflibLighthouseDroneController(info, connection)
        if DeckType.LIDAR in decks:
            raise UnsupportedDeckException(
                f"{info.id}: only a Multi-ranger deck detected, which is not supported yet"
            )
        raise NoLighthouseDeckException(info.id)
