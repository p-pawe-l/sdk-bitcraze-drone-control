"""Simple Python SDK for flying one or more Bitcraze Crazyflie drones."""

from sdk_bitcraze_drone_control.data_model.FlightState import FlightState
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.flight_logging.ConsoleLogger import ConsoleLogger
from sdk_bitcraze_drone_control.flight_logging.JsonFileLogger import JsonFileLogger
from sdk_bitcraze_drone_control.flight_logging.MultiLogger import MultiLogger
from sdk_bitcraze_drone_control.flight_logging.TextFileLogger import TextFileLogger
from sdk_bitcraze_drone_control.mock_drone_backend.MockDroneFactory import MockDroneFactory
from sdk_bitcraze_drone_control.user_api.Drone import Drone
from sdk_bitcraze_drone_control.user_api.PathPlanner import PathPlanner
from sdk_bitcraze_drone_control.user_api.Swarm import Swarm
from sdk_bitcraze_drone_control.user_api.SwarmSDK import SwarmSDK

__all__ = [
    "ConsoleLogger",
    "Drone",
    "FlightState",
    "JsonFileLogger",
    "MockDroneFactory",
    "MultiLogger",
    "PathPlanner",
    "Position",
    "Swarm",
    "SwarmSDK",
    "TextFileLogger",
]


def main() -> None:
    print("Hello from sdk-bitcraze-drone-control!")
