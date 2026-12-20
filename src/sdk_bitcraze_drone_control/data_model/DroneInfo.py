from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Self


@dataclass
class DroneInfo(ABC):
    def for_swarm(self) -> Self:
        """Return connection settings for a drone sharing a swarm transport.

        Args:
            None.

        Returns:
            The original settings unless the backend needs a shared-link profile.

        Raises:
            None.
        """
        return self

    @property
    @abstractmethod
    def id(self) -> str: ...

    @property
    @abstractmethod
    def name(self) -> str: ...
