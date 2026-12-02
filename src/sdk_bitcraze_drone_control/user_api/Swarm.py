from sdk_bitcraze_drone_control.data_model.DroneState import DroneState
from sdk_bitcraze_drone_control.data_model.Position import Position
from sdk_bitcraze_drone_control.user_api.Drone import Drone


class Swarm:
    def __init__(self, drones: list[Drone]):
        if len(drones) < 2:
            raise ValueError("A swarm requires at least 2 drones")
        self._drones = drones

    def drones(self) -> list[Drone]:
        return self._drones

    def prepare(self) -> dict[str, bool]: ...

    def takeoff(self, height: float) -> None: ...

    def goto(self, targets: dict[str, Position]) -> None: ...

    def rotate(self, targets: dict[str, float]) -> None: ...

    def follow(self, paths: dict[str, list[Position]]) -> None: ...

    def wait(self) -> None: ...

    def land(self) -> None: ...

    def stop(self) -> None: ...

    def states(self) -> dict[str, DroneState]: ...
