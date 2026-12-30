import math
from itertools import pairwise

from sdk_bitcraze_drone_control.data_model.Position import Position

MIN_CIRCLE_POINTS = 3


class PathPlanner:
    """Generates waypoint lists for Drone.follow() and Swarm.follow().

    Only does geometry: it does not check for walls or for collisions between drones.
    """

    @staticmethod
    def interpolate(start: Position, end: Position, max_dist: float) -> list[Position]:
        """Split a straight line into evenly spaced waypoints.

        When max_dist is bigger than the length of the line itself, returns one waypoint
        which is the end of the line.

        Args:
            start: Where the line begins, in meters.
            end: Where the line ends, in meters.
            max_dist: Longest allowed distance between evenly spaced waypoints in meters.

        Returns:
            The waypoints after `start`, up to and including `end`. `start` is left out
            because the drone is already there.

        Raises:
            ValueError: If max_dist is not finite and positive, or a coordinate is not finite.
        """
        if not math.isfinite(max_dist) or max_dist <= 0:
            raise ValueError("max_dist must be finite and positive")
        distance_m = start.distance_to(end)
        if not math.isfinite(distance_m):
            raise ValueError("Path coordinates must be finite")

        legs = max(1, math.ceil(distance_m / max_dist))
        waypoints = [
            Position(
                start.x + (end.x - start.x) * leg / legs,
                start.y + (end.y - start.y) * leg / legs,
                start.z + (end.z - start.z) * leg / legs,
            )
            for leg in range(1, legs)
        ]
        # Added as given, so rounding cannot move the destination.
        return [*waypoints, Position(end.x, end.y, end.z)]

    @staticmethod
    def interpolate_path(path: list[Position], max_dist: float) -> list[Position]:
        """Fill in a path so that no leg is longer than the limit.

        Args:
            path: At least two points to pass through in order, in meters.
            max_dist: Longest allowed distance between neighboring waypoints in meters.

        Returns:
            Every point of `path`, including the first, with waypoints added between them.

        Raises:
            ValueError: If path has fewer than two points, max_dist is not finite and
                positive, or a coordinate is not finite.
        """
        if len(path) < 2:
            raise ValueError("A path requires at least 2 points")
        first = path[0]
        waypoints = [Position(first.x, first.y, first.z)]
        for start, end in pairwise(path):
            waypoints.extend(PathPlanner.interpolate(start, end, max_dist))
        return waypoints

    @staticmethod
    def circle(
        center: Position, radius: float, points: int, looped: bool = False
    ) -> list[Position]:
        """Place evenly spaced waypoints on a horizontal circle.

        Args:
            center: Middle of the circle in meters; its z is the flight altitude.
            radius: Radius in meters.
            points: Number of waypoints, at least 3.

        Returns:
            The waypoints counterclockwise seen from above, starting at the +x side of the
            center. The first one is not repeated; append it again to fly a full loop.

        Raises:
            ValueError: If radius is not finite and positive, or points is below 3.
        """
        if not math.isfinite(radius) or radius <= 0:
            raise ValueError("Radius must be finite and positive")
        if points < MIN_CIRCLE_POINTS:
            raise ValueError(f"A circle requires at least {MIN_CIRCLE_POINTS} points")
        angles_rad = [math.tau * index / points for index in range(points)]
        circle = [
            Position(
                center.x + radius * math.cos(angle_rad),
                center.y + radius * math.sin(angle_rad),
                center.z,
            )
            for angle_rad in angles_rad
        ]
        if looped:
            return [*circle[1:], circle[0]]
        return circle

    @staticmethod
    def shift(path: list[Position], dx: float, dy: float) -> list[Position]:
        """Apply an offset to a Path along the x and y axes, for example to give each drone of a formation its own copy.

        Args:
            path: Waypoints to copy, in meters.
            dx: Offset along the x axis in meters.
            dy: Offset along the y axis in meters.

        Returns:
            New waypoints at the same altitudes; the original path is unchanged.

        Raises:
            None.
        """
        return [Position(waypoint.x + dx, waypoint.y + dy, waypoint.z) for waypoint in path]
