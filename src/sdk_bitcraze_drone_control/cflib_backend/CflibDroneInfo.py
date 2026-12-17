from dataclasses import dataclass, replace
from typing import Self
from urllib.parse import parse_qs, urlsplit

from sdk_bitcraze_drone_control.cflib_backend.DeckType import DeckType
from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo

SWARM_RADIO_RATE_HZ = 100


@dataclass
class CflibDroneInfo(DroneInfo):
    uri: str
    deck_type: DeckType

    def for_swarm(self) -> Self:
        """Pace Lighthouse radio polling so multiple links can share a Crazyradio.

        Args:
            None.

        Returns:
            Connection settings with a default cflib rate limit for Lighthouse radio links.
            Explicit limits and other transports are preserved.

        Raises:
            ValueError: If the URI is malformed.
        """
        if self.deck_type is not DeckType.LIGHTHOUSE or not self.uri.startswith("radio://"):
            return self
        uri = urlsplit(self.uri)
        if "rate_limit" in parse_qs(uri.query):
            return self
        query = f"{uri.query}&" if uri.query else ""
        paced = uri._replace(query=f"{query}rate_limit={SWARM_RADIO_RATE_HZ}")
        return replace(self, uri=paced.geturl())

    @property
    def id(self) -> str:
        # URI format: radio://<interface>/<channel>/<datarate>[/<address>];
        # with the factory address, drones differ only by channel.
        return f"ch{self.uri.split('/')[3]}"

    @property
    def name(self) -> str:
        return self.uri
