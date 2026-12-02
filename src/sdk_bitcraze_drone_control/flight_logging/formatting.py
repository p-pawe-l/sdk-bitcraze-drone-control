from datetime import datetime


def timestamp() -> str:
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def format_event(drone: str, event: str, data: dict) -> str:
    """One human-readable line: `<timestamp> [<drone>] <event> key=value ...`."""
    fields = " ".join(f"{key}={value}" for key, value in data.items())
    return f"{timestamp()} [{drone}] {event} {fields}".rstrip()
