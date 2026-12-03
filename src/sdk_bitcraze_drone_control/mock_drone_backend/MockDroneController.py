import functools
import queue
import random
import threading
import time
from dataclasses import dataclass, field
from typing import Any

from sdk_bitcraze_drone_control.backend.DroneController import DroneController
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.data_model.SensorReadings import SensorReadings
from sdk_bitcraze_drone_control.mock_drone_backend.MockDroneInfo import MockDroneInfo

MIN_BATTERY_V = 3.5

"""
TODO:
* Simulate battery <- when we are flying, batter is discharging
"""


def records_call(buffer: str):
    def decorator(func):
        @functools.wraps(func)
        def wrapper(self: Any, *args, **kwargs):
            getattr(self, buffer).append(func.__name__)
            return func(self, *args, **kwargs)

        return wrapper

    return decorator


@dataclass
class _FlightRequest:
    target: Position | None
    generation: int
    done: threading.Event = field(default_factory=threading.Event)
    reached: bool = False


class MockDroneController(DroneController):
    def __init__(
        self,
        info: MockDroneInfo,
        speed: float = 0.5,
        connection_delay_range: tuple[float, float] = (0.2, 1.5),
        disconnect_delay_range: tuple[float, float] = (0.5, 2.0),
        max_queue_size: int = 10,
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
        self.__flying: bool = False
        self.__yaw: float = 0.0
        self.__tick: float = 0.02

        self.__lock = threading.RLock()
        self.__changed = threading.Condition(self.__lock)
        self.__generation: int = 0

        self.__requests: queue.Queue[_FlightRequest] = queue.Queue(maxsize=max_queue_size)
        self.__worker = threading.Thread(target=self.__serve, name=f"{info.id}-flight", daemon=True)
        self.__worker.start()

    def _precheck_drone_state(self, what_to_check: list[tuple[bool, str]], action: str) -> None:
        problem = None
        for cond, prblm in what_to_check:
            if not cond:
                problem = prblm
                break
        if problem is not None:
            raise RuntimeError(f"{self._info.drone_id}: cannot {action} - {problem}")

    @records_call("commands")
    def connect(self, timeout: float) -> None:
        delay: float = random.uniform(*self.__connection_delay_range)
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
    def takeoff(self, height: float) -> None:
        self._precheck_drone_state(
            what_to_check=[
                (self.__is_connected, "not connected"),
                (self.__prepared, "not prepared"),
            ],
            action="takeoff",
        )

        self.__flying = True
        p: Position = self.get_position()
        takeoff_pos: Position = Position(x=p.x, y=p.y, z=height)
        self.__fly_and_wait(takeoff_pos)

    @records_call("commands")
    def goto(self, position: Position) -> None:
        self._precheck_drone_state(
            what_to_check=[
                (self.__is_connected, "not connected"),
                (self.__prepared, "not prepared"),
                (self.__flying, "not flying"),
            ],
            action="goto",
        )
        try:
            # Non blocking here
            self.__requests.put_nowait(self.__new_request(position))
        except queue.Full:
            raise RuntimeError(
                f"{self._info.id}: goto refused, {self.__requests.maxsize} moves already queued"
            ) from None

    @records_call("commands")
    def rotate(self, yaw: float) -> None:
        self._precheck_drone_state(
            what_to_check=[
                (self.__is_connected, "not connected"),
                (self.__prepared, "not prepared"),
                (self.__flying, "not flying"),
            ],
            action="rotate",
        )
        self.__yaw = yaw

    @records_call("commands")
    def land(self) -> None:
        if self.__fly_and_wait(None):
            self.__flying = False

    @records_call("commands")
    def stop(self) -> None:
        with self.__changed:
            self.__generation += 1
            self.__advance()
            self._target = self._position
            self.__changed.notify_all()

    def pending_moves(self) -> int:
        return self.__requests.unfinished_tasks

    def get_position(self) -> Position:
        with self.__lock:
            self.__advance()
            return self._position

    def get_readings(self) -> SensorReadings:
        p: Position = self.get_position()
        return SensorReadings(
            timestamp=time.time(),
            position=p,
            yaw=self.__yaw,
            battery_v=self._info.battery_v,
            # simulating bottom sensor of the drone for reading
            # distance beetwen drone and floor
            ranges={"down": p.z},
        )

    def __new_request(self, target: Position | None) -> _FlightRequest:
        with self.__lock:
            return _FlightRequest(target, self.__generation)

    def __fly_and_wait(self, target: Position | None) -> bool:
        request = self.__new_request(target)
        self.__requests.put(request)  # blocks while the queue is full
        request.done.wait()
        return request.reached

    def __serve(self) -> None:
        while True:
            # There thread is just sleeping until someting was added
            # to the queue
            request = self.__requests.get()
            try:
                self.__fly(request)
            finally:
                request.done.set()
                self.__requests.task_done()

    def __fly(self, request: _FlightRequest) -> None:
        with self.__changed:
            if request.generation != self.__generation:
                return

            self.__advance()
            # target = None ? <- someone called land()
            if request.target is None:
                p: Position = self._position
                land_pos: Position = Position(p.x, p.y, 0.0)
                request.target = land_pos

            self._target = request.target
            while request.generation == self.__generation:
                self.__advance()
                if self._position == request.target:
                    request.reached = True
                    return
                self.__changed.wait(self.__tick)

    def __advance(self) -> None:
        current_t: float = self.__clock()
        dt: float = current_t - self.__last_t
        self.__last_t = current_t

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
