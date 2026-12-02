import io
import json
import threading
from dataclasses import dataclass
from enum import Enum

from sdk_bitcraze_drone_control.flight_logging.ConsoleLogger import ConsoleLogger
from sdk_bitcraze_drone_control.flight_logging.JsonFileLogger import JsonFileLogger
from sdk_bitcraze_drone_control.flight_logging.MultiLogger import MultiLogger
from sdk_bitcraze_drone_control.flight_logging.TextFileLogger import TextFileLogger


@dataclass
class Point:
    x: float
    y: float


class Mode(Enum):
    FLYING = 1


def test_console_logger_writes_drone_event_and_data():
    stream = io.StringIO()
    logger = ConsoleLogger(stream)

    logger.log("ch80", "takeoff", {"height": 0.5})

    line = stream.getvalue().strip()
    assert line.endswith("[ch80] takeoff height=0.5")
    assert line[:4].isdigit()  # starts with an ISO timestamp


def test_console_logger_defaults_to_stdout(capsys):
    ConsoleLogger().log("d1", "connected", {})

    assert "[d1] connected" in capsys.readouterr().out


def test_text_file_logger_appends_lines(tmp_path):
    path = tmp_path / "logs" / "flight.log"
    logger = TextFileLogger(str(path))

    logger.log("d1", "connected", {})
    logger.log("d1", "land", {})
    logger.close()

    lines = path.read_text().splitlines()
    assert [line.split(" ", 1)[1] for line in lines] == ["[d1] connected", "[d1] land"]


def test_text_file_logger_ignores_events_after_close(tmp_path):
    path = tmp_path / "flight.log"
    logger = TextFileLogger(str(path))
    logger.close()

    logger.log("d1", "late", {})

    assert path.read_text() == ""


def test_json_file_logger_writes_one_object_per_line(tmp_path):
    path = tmp_path / "flight.jsonl"
    logger = JsonFileLogger(str(path))

    logger.log("d1", "goto", {"target": Point(1.0, 2.0), "mode": Mode.FLYING})
    logger.close()

    record = json.loads(path.read_text())
    assert record["drone"] == "d1"
    assert record["event"] == "goto"
    assert record["data"] == {"target": {"x": 1.0, "y": 2.0}, "mode": "FLYING"}
    assert "timestamp" in record


def test_file_logger_is_safe_to_use_from_many_threads(tmp_path):
    path = tmp_path / "flight.jsonl"
    logger = JsonFileLogger(str(path))

    def log_many(drone: str) -> None:
        for i in range(200):
            logger.log(drone, "reading", {"i": i})

    threads = [threading.Thread(target=log_many, args=(f"d{n}",)) for n in range(4)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    logger.close()

    lines = path.read_text().splitlines()
    assert len(lines) == 800
    assert all(json.loads(line)["event"] == "reading" for line in lines)


def test_multi_logger_forwards_to_every_logger(tmp_path):
    first, second = io.StringIO(), io.StringIO()
    logger = MultiLogger(ConsoleLogger(first), ConsoleLogger(second))

    logger.log("d1", "land", {})
    logger.close()

    assert "[d1] land" in first.getvalue()
    assert "[d1] land" in second.getvalue()
