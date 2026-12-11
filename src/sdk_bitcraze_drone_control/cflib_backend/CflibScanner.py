import cflib.crtp

from sdk_bitcraze_drone_control.backend.Scanner import Scanner
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo


class CflibScanner(Scanner):
    """Finds drones over Crazyradio. Prototype: every drone is assumed to have a Flow deck."""

    def scan(self) -> list[DroneInfo]:
        cflib.crtp.init_drivers()
        return [CflibDroneInfo(uri, DeckType.LIGHTHOUSE) for uri, _ in cflib.crtp.scan_interfaces()]
