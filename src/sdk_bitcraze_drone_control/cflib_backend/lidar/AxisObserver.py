import math

GRAVITY = 9.81
READING_LATENCY_SECONDS = 0.15
POSITION_CORRECTION_GAIN = 0.3
SPEED_CORRECTION_GAIN = 0.5
PULL_CORRECTION_GAIN = 0.6
MAX_PULL_DEGREES = 3.0


def acceleration_from_tilt(tilt_degrees: float) -> float:
    return -GRAVITY * math.radians(tilt_degrees)


class AxisObserver:
    def __init__(self, trim_degrees: float) -> None:
        self.position = 0.0
        self.speed = 0.0
        self.pull = GRAVITY * math.radians(trim_degrees)
        self.ready = False
        self.last_reading_time = -math.inf
        self._predicted_positions: list[tuple[float, float]] = []

    def predict(self, now: float, tilt_degrees: float, step_seconds: float) -> None:
        if not self.ready:
            return
        acceleration = acceleration_from_tilt(tilt_degrees) + self.pull
        self.position += self.speed * step_seconds + acceleration * step_seconds**2 / 2
        self.speed += acceleration * step_seconds
        self._predicted_positions.append((now, self.position))
        oldest_needed = now - 2 * READING_LATENCY_SECONDS
        self._predicted_positions = [
            (time, position)
            for time, position in self._predicted_positions
            if time >= oldest_needed
        ]

    def correct(self, now: float, measured_position: float, walls_changed: bool) -> None:
        self.last_reading_time = now
        if not self.ready or walls_changed:
            self.position = measured_position
            self.ready = True
            self._predicted_positions.clear()
            return
        reading_moment = now - READING_LATENCY_SECONDS
        error = measured_position - self._position_predicted_for(reading_moment)
        self.position += POSITION_CORRECTION_GAIN * error
        self.speed += SPEED_CORRECTION_GAIN * error
        largest_pull = GRAVITY * math.radians(MAX_PULL_DEGREES)
        self.pull = max(-largest_pull, min(largest_pull, self.pull + PULL_CORRECTION_GAIN * error))

    def pull_tilt_degrees(self) -> float:
        return math.degrees(self.pull / GRAVITY)

    def _position_predicted_for(self, moment: float) -> float:
        predictions_until_then = [
            position for time, position in self._predicted_positions if time <= moment
        ]
        return predictions_until_then[-1] if predictions_until_then else self.position
