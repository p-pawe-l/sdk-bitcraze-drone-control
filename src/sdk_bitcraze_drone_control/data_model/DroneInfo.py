from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass
class DroneInfo(ABC):
    @property
    @abstractmethod
    def id(self) -> str: ...

    @property
    @abstractmethod
    def name(self) -> str: ...
