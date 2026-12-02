from sdk_bitcraze_drone_control.flight_logging.FlightLogger import FlightLogger


class MultiLogger(FlightLogger):
    """Sends every event to several loggers, e.g. the console and a file at once."""

    def __init__(self, *loggers: FlightLogger):
        self._loggers = loggers

    def log(self, drone: str, event: str, data: dict) -> None:
        for logger in self._loggers:
            logger.log(drone, event, data)

    def close(self) -> None:
        for logger in self._loggers:
            logger.close()
