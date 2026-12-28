"""Waiting for a flight command, which stop() or lost walls may end early.

The high-level commander only sends a target to the drone and returns at once, but Drone
expects every command to block until it is done. So every command waits here, checking
every POLL_SECONDS whether:
- its time is up or its condition is met: the wait returns True;
- stop() interrupted it: the wait returns False, and the command ends quietly;
- the walls were lost and the drone aborted the flight: the wait raises, so Drone
  records the error.

An abort stays until land() clears it, so every command after it raises too. An
interrupt is cleared when the next command begins.
"""

import threading
import time
from collections.abc import Callable

POLL_SECONDS = 0.05


def never() -> bool:
    return False


class FlightCommandWait:
    def __init__(self, drone_id: str) -> None:
        self._drone_id = drone_id
        self._interrupted = threading.Event()
        self.abort_reason: str | None = None

    def begin_command(self) -> None:
        self._interrupted.clear()
        if self.abort_reason is not None:
            raise RuntimeError(f"{self._drone_id}: {self.abort_reason}, land first")

    def begin_landing(self) -> None:
        self._interrupted.clear()

    def interrupt(self) -> None:
        self._interrupted.set()

    def abort(self, reason: str) -> None:
        self.abort_reason = reason

    def clear_abort(self) -> None:
        self.abort_reason = None

    def wait(
        self,
        seconds: float,
        until: Callable[[], bool] = never,
        raise_on_abort: bool = True,
    ) -> bool:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and not until():
            if self._interrupted.is_set():
                return False
            if raise_on_abort and self.abort_reason is not None:
                raise RuntimeError(f"{self._drone_id}: {self.abort_reason}, landing")
            time.sleep(POLL_SECONDS)
        return True
