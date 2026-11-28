"""Unit tests for DC brush motor and Pch MOSFET short-brake model (T2-1)."""

import numpy as np

from mini4dsim.sim.motor_model import Mini4wdMotorModel


def test_forward_pwm_torque_speed_linearity() -> None:
    motor = Mini4wdMotorModel("torque_tuned")
    t_stall, rpm0, v_batt = motor.compute_wheel_torques(np.zeros(4), pwm_duty=1.0, brake_en=False)
    t_mid, rpm_mid, _ = motor.compute_wheel_torques(np.full(4, 150.0), pwm_duty=1.0, brake_en=False)
    t_half_pwm, _, _ = motor.compute_wheel_torques(np.zeros(4), pwm_duty=0.5, brake_en=False)

    assert v_batt == 2.60
    assert rpm0 == 0.0
    assert rpm_mid > 0.0
    assert np.all(t_stall > 0.0)
    assert np.all(t_stall > t_mid)
    assert np.all(t_mid > 0.0)
    assert np.allclose(t_half_pwm, t_stall * 0.5, rtol=1e-3)


def test_no_reverse_drive_for_negative_pwm() -> None:
    motor = Mini4wdMotorModel("torque_tuned")
    t_neg, _, _ = motor.compute_wheel_torques(np.zeros(4), pwm_duty=-0.8, brake_en=False)
    assert np.allclose(t_neg, 0.0)


def test_short_brake_stronger_than_coast() -> None:
    motor = Mini4wdMotorModel("torque_tuned")
    omegas = np.full(4, 200.0)
    t_coast, _, _ = motor.compute_wheel_torques(omegas, pwm_duty=0.0, brake_en=False)
    t_brake, _, _ = motor.compute_wheel_torques(omegas, pwm_duty=0.0, brake_en=True)

    assert np.all(t_coast < 0.0)
    assert np.all(t_brake < t_coast * 5.0)
