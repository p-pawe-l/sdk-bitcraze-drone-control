from cflib.positioning.motion_commander import MotionCommander

from sdk_bitcraze_drone_control.cflib_backend.CflibDroneController import CflibDroneController
from sdk_bitcraze_drone_control.cflib_backend.CflibDroneInfo import CflibDroneInfo
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings
from sdk_bitcraze_drone_control.cflib_backend.WallPosition import WallPosition
from sdk_bitcraze_drone_control.cflib_backend.Room import Room


VELOCITY = 0.3  # m/s, kept low for the first flights


class CflibLidarDroneController(CflibDroneController):
    MAX_ROLL_VALUE_IN_DEGRESS = 30
    MAX_PITCH_VALUE_IN_DEGRESS = 30
    DELTA_THRESHOLD = 0.05 # m
    DESTINATION_ATTEMPTS_THRESHOLD = 10
    
    def __init__(self, info: CflibDroneInfo, room: Room):
        super().__init__(info)
        self._mc: MotionCommander | None = None  # created at takeoff
        self._wall_position: WallPosition = WallPosition(room)
        self._height: float | None = None

    def takeoff(self, height: float) -> None:
        self._mc = MotionCommander(self._scf, default_height=height)
        self._mc.take_off(height, VELOCITY)
        self._height = height

    def get_readings(self) -> SensorReadings:
        with super()._values_lock:
            readed_values = dict(super()._values)
        # Update readings from universal controller with lidar readings
        readings: SensorReadings = super().get_readings()
        readings.ranges = {
            "range.front" : readed_values["range.front"],
            "range.back" : readed_values["range.back"],
            "range.up" : readed_values["range.up"],
            "range.left": readed_values["range.left"],
            "range.right": readed_values["range.right"],
            "range.zrange": readed_values["range.zrange"]
        }
        
        return readings

    def goto(self, position: Position) -> None:
        """Naive verison of goto based on lidars"""
        yawrate: float = 0.0
        destination_attempts: int = 0
        thrust = None
        
        while True:
            readings: SensorReadings = self.get_readings()
            delta_z: float = position.z - readings.position.z
            
            if delta_z > 0: self._mc.up(delta_z)
            elif delta_z < 0: self._mc.down(abs(delta_z))
            self._height += delta_z
            readings = self.get_readings()
            delta_x: float = position.x - readings.position.x
            delta_y: float = position.y - readings.position.y
            thrust = readings.thrust # Need to add thrust to sensor readings
            
            in_destination: bool = delta_x <= self.DELTA_THRESHOLD and delta_y <= self.DELTA_THRESHOLD
            if (in_destination): destination_attempts += 1
            if (in_destination and destination_attempts > self.DESTINATION_ATTEMPTS_THRESHOLD):
                break
            
            roll: float = self.MAX_ROLL_VALUE_IN_DEGRESS * (delta_x / self._wall_position._room.length)
            pitch: float = self.MAX_PITCH_VALUE_IN_DEGRESS * (delta_y / self._wall_position._room.width)
            
            super()._cf.commander.send_setpoint(roll, pitch, yawrate, thrust)
            self._wall_position.update(readings.ranges)
        
        super()._cf.commander.send_setpoint(0.0, 0.0, yawrate, thrust)

    def rotate(self, yaw: float) -> None:
        raise NotImplementedError("rotate is not supported by the prototype")

    def land(self) -> None:
        if self._mc is not None:
            self._mc.land(VELOCITY)
            self._mc = None

    def stop(self) -> None:
        """Hovers in place. A move already running finishes first (MotionCommander blocks)."""
        if self._mc is not None:
            self._mc.stop()

    def _commander(self) -> MotionCommander:
        if self._mc is None:
            raise RuntimeError(f"{self._info.id}: not flying, take off first")
        return self._mcr 
