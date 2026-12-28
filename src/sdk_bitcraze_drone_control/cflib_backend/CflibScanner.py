import cflib.crtp

from sdk_bitcraze_drone_control.backend.Scanner import Scanner
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo


class CflibScanner(Scanner):
    """Finds the addresses of drones in reach; their decks are known only after connecting."""

    def scan(self) -> list[DroneInfo]:
        cflib.crtp.init_drivers()
        return [CflibDroneInfo(uri) for uri, _ in cflib.crtp.scan_interfaces()]
