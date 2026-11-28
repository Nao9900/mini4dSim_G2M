"""Unit tests for Mini 4WD 24B/128B lockstep packet protocol (T2-3)."""

import pytest

from mini4dsim.bridge.mini4wd_protocol import (
    M4WD_CMD_STRUCT,
    M4WD_STATE_STRUCT,
    Mini4wdCommandPacket,
    Mini4wdStatePacket,
    pack_m4wd_command,
    pack_m4wd_state,
    unpack_m4wd_command,
    unpack_m4wd_state,
)


def test_m4wd_command_roundtrip() -> None:
    cmd = Mini4wdCommandPacket(step_id=12.0, pwm_duty=0.72, brake_en=1.0)
    raw = pack_m4wd_command(cmd)
    assert len(raw) == 24
    assert M4WD_CMD_STRUCT.size == 24
    assert unpack_m4wd_command(raw) == cmd


def test_m4wd_state_roundtrip() -> None:
    st = Mini4wdStatePacket(
        sim_time=0.45,
        imu_ax=1.2,
        imu_ay=-4.5,
        imu_az=9.81,
        imu_gx=0.05,
        imu_gy=-0.3,
        imu_gz=2.4,
        v_batt=2.6,
        motor_rpm=9500.0,
        wheel_speed=3.2,
        pos_x=0.5,
        pos_y=-0.54,
        pos_z=0.02,
        roll=0.01,
        pitch=-0.12,
        yaw=1.57,
    )
    raw = pack_m4wd_state(st)
    assert len(raw) == 128
    assert M4WD_STATE_STRUCT.size == 128
    assert unpack_m4wd_state(raw) == st


def test_m4wd_size_validation() -> None:
    with pytest.raises(ValueError):
        unpack_m4wd_command(b"bad")
    with pytest.raises(ValueError):
        unpack_m4wd_state(b"bad")
