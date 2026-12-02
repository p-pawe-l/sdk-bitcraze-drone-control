from sdk_bitcraze_drone_control.data_model.Position import Position


class PathPlanner:
    @staticmethod
    def interpolate(start: Position, end: Position, max_dist: float) -> list[Position]: ...

    @staticmethod
    def circle(center: Position, radius: float, points: int) -> list[Position]: ...

    @staticmethod
    def shift(path: list[Position], dx: float, dy: float) -> list[Position]: ...
