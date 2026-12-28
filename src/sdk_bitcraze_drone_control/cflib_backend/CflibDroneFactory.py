from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.backend.DroneFactory import DroneFactory
from sdk_bitcraze_drone_control.backend.Scanner import Scanner
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.CflibLighthouseDroneController import (
    CflibLighthouseDroneController,
)
from sdk_bitcraze_drone_control.cflib_backend.CflibScanner import CflibScanner
from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType
from sdk_bitcraze_drone_control.cflib_backend.lidar.CflibLidarDroneController import (
    CflibLidarDroneController,
)
from sdk_bitcraze_drone_control.cflib_backend.lidar.Room import Room
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo


class CflibDroneFactory(DroneFactory):
    def __init__(self, room: Room | None = None):
        """`room` is needed by Multi-ranger (LIDAR) drones: they measure in it."""
        self._room = room

    def create_scanner(self) -> Scanner:
        return CflibScanner()

    def create_controller(self, info: DroneInfo) -> DroneController:
        if not isinstance(info, CflibDroneInfo):
            raise TypeError("CflibDroneFactory requires CflibDroneInfo")
        match info.deck_type:
            case DeckType.LIGHTHOUSE:
                return CflibLighthouseDroneController(info)
            case DeckType.LIDAR:
                if self._room is None:
                    raise ValueError(
                        "A Multi-ranger drone needs the room: "
                        "CflibDroneFactory(room=Room(length, width))"
                    )
                return CflibLidarDroneController(info, self._room)
