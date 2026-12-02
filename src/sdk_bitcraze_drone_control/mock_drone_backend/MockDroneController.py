import functools
import random
import time
from typing import Any

from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings
from sdk_bitcraze_drone_control.mock_drone_backend.MockDroneInfo import MockDroneInfo

MIN_BATTERY_V = 3.5  # a real Crazyflie should not take off below roughly this voltage


def records_call(buffer: str):
    def decorator(func):
        @functools.wraps(func)
        def wrapper(self: Any, *args, **kwargs):
            getattr(self, buffer).append(func.__name__)
            return func(self, *args, **kwargs)

        return wrapper

    return decorator


class MockDroneController(DroneController):
    def __init__(
        self,
        info: MockDroneInfo,
        speed: float = 0.5,
        connection_delay_range: tuple[float, float] = (0.2, 1.5),
        disconnect_delay_range: tuple[float, float] = (0.5, 2.0),
    ):
        self._info = info
        self._position = info.start
        self._target = info.start
        self.commands: list[str] = []  # every command issued, for assertions in tests

        self.__speed: float = speed  # m/s
        self.__clock = time.monotonic
        self.__last_t: float = self.__clock()

        self.__connection_delay_range = connection_delay_range  # s
        self.__disconnect_delay_range = disconnect_delay_range  # s
        self.__is_connected: bool = False
        self.__prepared: bool = False

    def _advance_in_time(self) -> None:
        current_t: float = self.__clock()
        dt: float = current_t - self.__last_t
        self.__last_t = current_t

        # dx(t) / dt = v(t) dx(t) = v(t) * dt
        # x(t) = v(t) * t + C
        # we assume that in t=0, x(t) = self._position
        # x(t) = v(t) * t + pos
        step = self.__speed * dt
        d = self._position.distance_to(self._target)

        if d <= step:
            self._position = self._target
        else:
            f = step / d
            p, t = self._position, self._target
            self._position = Position(
                p.x + (t.x - p.x) * f, p.y + (t.y - p.y) * f, p.z + (t.z - p.z) * f
            )

    @records_call("commands")
    def connect(self, timeout: float) -> None:
        delay: float = random.uniform(*self.__connection_delay_range)
        # A drone that answers after `delay` is connected then; one that is slower
        # than the timeout makes us wait for the whole timeout and fail.
        time.sleep(min(delay, max(timeout, 0.0)))
        if delay > timeout:
            raise TimeoutError(f"{self._info.id}: no link after {timeout} s")
        self.__is_connected = True

    @records_call("commands")
    def disconnect(self) -> None:
        delay: float = random.uniform(*self.__disconnect_delay_range)
        time.sleep(delay)
        self.__is_connected = False
        self.__prepared = False

    def is_connected(self) -> bool:
        return self.__is_connected

    @records_call("commands")
    def prepare(self) -> bool:
        self.__prepared = self.__is_connected and self._info.battery_v >= MIN_BATTERY_V
        return self.__prepared

    @records_call("commands")
    def takeoff(self, height: float) -> None: ...

    @records_call("commands")
    def goto(self, position: Position) -> None:
        # Bring the position up to date first: otherwise the time spent hovering
        # at the old target would count as flight time towards the new one.
        self._advance_in_time()
        self._target = position

    @records_call("commands")
    def rotate(self, yaw: float) -> None: ...

    @records_call("commands")
    def land(self) -> None: ...

    @records_call("commands")
    def stop(self) -> None: ...

    def get_position(self) -> Position:
        self._advance_in_time()
        return self._position

    def get_readings(self) -> SensorReadings: ...
