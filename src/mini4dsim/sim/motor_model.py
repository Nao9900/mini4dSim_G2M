"""DC brush motor + Pch MOSFET short-brake physics model (mini4wd-motor-driver)."""

from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class MotorParams:
    """Electrical and drivetrain parameters for a 130-size Mini 4WD motor."""

    name: str
    v_batt: float = 2.60       # 2x Ni-MH nominal voltage [V]
    gear_ratio: float = 3.70   # High-speed EX / MA gear ratio
    drivetrain_eff: float = 0.80
    r_motor: float = 0.55      # Armature + FET + brush resistance [Ohm]
    r_short: float = 0.08      # Pch MOSFET short-brake resistance [Ohm]
    k_e: float = 0.00125       # Back-EMF constant [V / (rad/s)]
    k_t: float = 0.00125       # Torque constant [N*m / A]
    viscous_drag: float = 1.0e-6  # Per-wheel bearing/gear viscous drag [N*m*s/rad]
    sync_gain: float = 1.0e-4  # Rigid 4WD shaft coupling gain [N*m*s/rad]


MOTOR_PRESETS: dict[str, MotorParams] = {
    "normal": MotorParams(
        name="normal",
        k_e=0.00145,
        k_t=0.00145,
        r_motor=0.70,
    ),
    "torque_tuned": MotorParams(
        name="torque_tuned",
        k_e=0.00125,
        k_t=0.00125,
        r_motor=0.55,
    ),
    "light_dash": MotorParams(
        name="light_dash",
        k_e=0.00095,
        k_t=0.00105,
        r_motor=0.42,
    ),
    "hyper_dash": MotorParams(
        name="hyper_dash",
        gear_ratio=3.50,
        drivetrain_eff=0.82,
        k_e=0.00060,
        k_t=0.00115,
        r_motor=0.20,
    ),
}


class Mini4wdMotorModel:
    """Models forward-only PWM drive and Pch MOSFET short-brake per mini4wd-motor-driver."""

    def __init__(self, params: MotorParams | str = "torque_tuned") -> None:
        if isinstance(params, str):
            if params not in MOTOR_PRESETS:
                raise ValueError(f"Unknown motor preset {params!r}; expected one of {sorted(MOTOR_PRESETS)}")
            self.params = MOTOR_PRESETS[params]
        else:
            self.params = params

    def compute_wheel_torques(
        self,
        wheel_omegas: np.ndarray,
        pwm_duty: float,
        brake_en: bool,
    ) -> tuple[np.ndarray, float, float]:
        """Compute 4-wheel torques [N*m], motor speed [rpm], and battery voltage [V]."""
        p = self.params
        omegas = np.asarray(wheel_omegas, dtype=np.float64).reshape(4)
        omega_w = float(np.mean(omegas))
        omega_m = omega_w * p.gear_ratio
        motor_rpm = omega_m * 60.0 / (2.0 * math.pi)

        duty = float(np.clip(pwm_duty, 0.0, 1.0))

        if duty > 1e-4:
            # Forward-only Nch MOSFET PWM drive
            v_eff = duty * p.v_batt
            current = max((v_eff - p.k_e * omega_m) / p.r_motor, 0.0)
            tau_m = p.k_t * current
            tau_wheel_total = tau_m * p.gear_ratio * p.drivetrain_eff
        elif brake_en:
            # Pch MOSFET short-brake across motor terminals
            i_brake = (p.k_e * omega_m) / (p.r_motor + p.r_short)
            tau_m = -p.k_t * i_brake
            tau_wheel_total = tau_m * p.gear_ratio * p.drivetrain_eff
        else:
            # Coasting
            tau_wheel_total = 0.0

        per_wheel_base = tau_wheel_total / 4.0
        drag = -p.viscous_drag * omegas
        shaft_sync = p.sync_gain * (omega_w - omegas)
        torques = per_wheel_base + drag + shaft_sync
        return torques.astype(np.float32), float(motor_rpm), float(p.v_batt)
