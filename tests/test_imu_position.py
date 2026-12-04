import math

import pytest

from sdk_bitcraze_drone_control.cflib_backend.ImuPosition import (
    CALIBRATION,
    G,
    ImuPosition,
    to_heading,
    world_acceleration,
)

PERIOD_MS = 10


def packet(ax: float = 0.0, ay: float = 0.0, az: float = 1.0, yaw: float = 0.0) -> dict:
    """A level drone: accelerations in g, as the Crazyflie logs them."""
    return {
        "acc.x": ax,
        "acc.y": ay,
        "acc.z": az,
        "stabilizer.roll": 0.0,
        "stabilizer.pitch": 0.0,
        "stabilizer.yaw": yaw,
    }


def feed(imu: ImuPosition, start_ms: int, seconds: float, **values: float) -> int:
    """Sends packets every 10 ms; returns the next timestamp."""
    t = start_ms
    for _ in range(round(seconds * 1000 / PERIOD_MS)):
        imu.on_data(t, packet(**values))
        t += PERIOD_MS
    return t


def calibrated(friction: float = 0.0, bias_x: float = 0.0, yaw: float = 0.0) -> tuple:
    imu = ImuPosition(friction=friction)
    t = feed(imu, 0, CALIBRATION + 0.02, ax=bias_x, yaw=yaw)
    assert imu.calibrated
    return imu, t


def test_level_drone_reads_no_acceleration():
    assert world_acceleration(packet()) == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)


def test_calibration_waits_and_reports():
    imu = ImuPosition()
    feed(imu, 0, CALIBRATION / 2)
    assert not imu.calibrated
    assert not imu.wait_calibrated(0.01)
    feed(imu, int(CALIBRATION / 2 * 1000), CALIBRATION / 2 + 0.02)
    assert imu.wait_calibrated(0.01)


def test_constant_acceleration_integrates_twice():
    imu, t = calibrated()
    feed(imu, t, 1.0, ax=0.1)  # 0.981 m/s^2 for 1 s
    assert imu.velocity[0] == pytest.approx(0.1 * G, rel=0.02)
    assert imu.position[0] == pytest.approx(0.5 * 0.1 * G, rel=0.03)
    assert abs(imu.position[1]) < 1e-9


def test_bias_measured_while_still_is_removed():
    imu, t = calibrated(bias_x=0.02)
    feed(imu, t, 2.0, ax=0.02)  # the same reading: no motion
    assert imu.position[0] == pytest.approx(0.0, abs=1e-6)


def test_velocity_fades_once_still():
    imu, t = calibrated(friction=5.0)
    t = feed(imu, t, 0.5, ax=0.2)  # moving: well above the still threshold
    assert not imu.still
    moving = imu.velocity[0]
    feed(imu, t, 1.5)  # no acceleration: looks still after 0.2 s, then fades
    assert imu.still
    assert abs(imu.velocity[0]) < 0.01 * moving


def test_reset_keeps_calibration_and_starts_from_rest():
    imu, t = calibrated(bias_x=0.02)
    t = feed(imu, t, 0.5, ax=0.12)
    imu.reset()
    assert imu.position == [0.0, 0.0, 0.0]
    assert imu.velocity == [0.0, 0.0, 0.0]
    feed(imu, t, 1.0, ax=0.02)
    assert imu.position[0] == pytest.approx(0.0, abs=1e-6)


def test_xy_and_body_state_use_the_heading():
    # facing room +y: a push towards room +x is to the drone's right
    imu, t = calibrated(yaw=90.0)
    acc = 0.1  # g, in the drone's own axes: forward
    feed(imu, t, 1.0, ax=acc, yaw=90.0)
    forward, left = imu.xy()
    assert forward > 0.4 and abs(left) < 1e-6
    x, y, vx, vy = imu.body_state()
    assert x == pytest.approx(forward) and vx == pytest.approx(acc * G, rel=0.02)
    assert abs(y) < 1e-6 and abs(vy) < 1e-6


def test_to_heading():
    assert to_heading(1.0, 0.0, 90.0) == pytest.approx((0.0, -1.0), abs=1e-9)
    assert to_heading(1.0, 1.0, 45.0) == pytest.approx((math.sqrt(2), 0.0), abs=1e-9)


def test_gaps_are_counted():
    imu, t = calibrated()
    imu.on_data(t + 500, packet())
    assert imu.gaps == 1
