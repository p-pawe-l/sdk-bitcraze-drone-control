from dataclasses import dataclass

from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo


@dataclass
class CflibDroneInfo(DroneInfo):
    uri: str
    deck_type: DeckType

    @property
    def id(self) -> str:
        # URI format: radio://<interface>/<channel>/<datarate>[/<address>];
        # with the factory address, drones differ only by channel.
        return f"ch{self.uri.split('/')[3]}"

    @property
    def name(self) -> str:
        return self.uri
