from dataclasses import dataclass

from sdk_bitcraze_drone_control.data_model.DroneInfo import DroneInfo
from sdk_bitcraze_drone_control.data_model.FlightState import FlightState
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings


@dataclass
class DroneState:
    info: DroneInfo
    connected: bool
    flight: FlightState
    readings: SensorReadings
