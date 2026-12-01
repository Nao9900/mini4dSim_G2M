"""Genesis physics integration tests for MA-chassis Mini 4WD + roofless 3D LC (T2-4)."""

import math
import numpy as np
import pytest

from mini4dsim.sim.mini4wd_sim import (
    CHASSIS_FRICTION,
    ROLLER_FRICTION,
    Mini4wdSimCore,
    is_course_out,
)


def test_mini4wd_two_laps_through_3d_lc_and_imu() -> None:
    sim = Mini4wdSimCore(dt=0.01, show_viewer=False, backend="cuda", motor_preset="torque_tuned")
    try:
        s0 = sim.reset()
        assert s0.sim_time == pytest.approx(0.0, abs=1e-9)

        states = [s0]
        for _ in range(950):  # 9.5 seconds at controlled safe PWM
            st = sim.step(pwm_duty=0.58, brake_en=False)
            vals = [
                st.sim_time, st.imu_ax, st.imu_ay, st.imu_az,
                st.imu_gx, st.imu_gy, st.imu_gz, st.motor_rpm,
                st.wheel_speed, st.pos_x, st.pos_y, st.pos_z,
                st.roll, st.pitch, st.yaw,
            ]
            assert all(math.isfinite(v) for v in vals), f"Non-finite state: {st}"
            assert not is_course_out(st), (
                f"Unexpected course-out at t={st.sim_time:.2f}s: pos=({st.pos_x:.3f}, {st.pos_y:.3f}, {st.pos_z:.3f}) "
                f"rpy=({st.roll:.2f}, {st.pitch:.2f}, {st.yaw:.2f})"
            )
            states.append(st)

        xs = [s.pos_x for s in states]
        ys = [s.pos_y for s in states]
        zs = [s.pos_z for s in states]
        path_len = sum(math.hypot(xs[i + 1] - xs[i], ys[i + 1] - ys[i]) for i in range(len(xs) - 1))

        max_z = max(zs)
        max_gz = max(abs(s.imu_gz) for s in states)
        max_ay = max(abs(s.imu_ay) for s in states)
        max_gy = max(abs(s.imu_gy) for s in states)

        bot_ys = [s.pos_y for s in states if abs(s.pos_x) < 0.25 and s.pos_y < 0.0]
        visited_outer_bot = any(y < -0.49 for y in bot_ys)
        visited_inner_bot = any(y > -0.47 for y in bot_ys)

        print(
            f"[T2-4 safe] path={path_len:.2f}m max_z={max_z:.3f}m "
            f"max|gz|={max_gz:.2f} max|ay|={max_ay:.2f} max|gy|={max_gy:.2f} "
            f"outer_bot={visited_outer_bot} inner_bot={visited_inner_bot}"
        )

        assert max_z > 0.055, f"Expected LC overpass climb > 0.055 m, got {max_z:.4f}"
        assert path_len >= 9.0, f"Expected >= 9.0 m (~2 laps), got {path_len:.3f}"
        assert visited_outer_bot and visited_inner_bot, "Car did not traverse both lanes via 3D LC"
        assert max_gz > 1.5, f"Expected corner yaw rate > 1.5 rad/s, got {max_gz:.3f}"
        assert max_ay > 2.0, f"Expected corner lateral accel > 2.0 m/s^2, got {max_ay:.3f}"
        assert max_gy > 0.5, f"Expected LC pitch gyro > 0.5 rad/s, got {max_gy:.3f}"
    finally:
        sim.close()


def test_short_brake_vs_coast_deceleration() -> None:
    sim = Mini4wdSimCore(dt=0.01, show_viewer=False, backend="cuda", motor_preset="torque_tuned")
    try:
        sim.reset()
        for _ in range(35):
            sim.step(pwm_duty=0.95, brake_en=False)
        for _ in range(30):
            st_coast = sim.step(pwm_duty=0.0, brake_en=False)

        sim.reset()
        for _ in range(35):
            sim.step(pwm_duty=0.95, brake_en=False)
        for _ in range(30):
            st_brake = sim.step(pwm_duty=0.0, brake_en=True)

        print(
            f"[T2-4 brake] coast_speed={st_coast.wheel_speed:.3f} m/s, "
            f"short_brake_speed={st_brake.wheel_speed:.3f} m/s"
        )
        assert st_brake.wheel_speed < st_coast.wheel_speed - 0.18, (
            f"Short brake ({st_brake.wheel_speed:.3f}) not significantly slower than coast ({st_coast.wheel_speed:.3f})"
        )
    finally:
        sim.close()


def test_high_speed_course_out_without_roof() -> None:
    sim = Mini4wdSimCore(dt=0.01, show_viewer=False, backend="cuda", motor_preset="hyper_dash")
    try:
        sim.reset()
        course_out_state = None
        peak_speed = 0.0
        for _ in range(500):  # up to 5.0 seconds full throttle
            st = sim.step(pwm_duty=1.0, brake_en=False)
            peak_speed = max(peak_speed, st.wheel_speed)
            if is_course_out(st):
                course_out_state = st
                break

        assert course_out_state is not None, (
            f"Expected high-speed hyper_dash car to course out without roof (peak_speed={peak_speed:.2f} m/s)"
        )
        print(
            f"[T2-4 course-out] t={course_out_state.sim_time:.2f}s peak_speed={peak_speed:.2f} m/s "
            f"pos=({course_out_state.pos_x:.3f}, {course_out_state.pos_y:.3f}, {course_out_state.pos_z:.3f}) "
            f"rpy=({course_out_state.roll:.2f}, {course_out_state.pitch:.2f}, {course_out_state.yaw:.2f})"
        )
    finally:
        sim.close()


def test_guide_rollers_spin_freely_on_corner_wall_contact() -> None:
    sim = Mini4wdSimCore(dt=0.01, show_viewer=False, backend="cuda", motor_preset="torque_tuned")
    try:
        s0 = sim.reset()
        assert float(sim.car.get_link("fl_wheel").geoms[0].get_friction()) == pytest.approx(1.0, abs=1e-4)
        assert float(sim.car.get_link("fl_roller").geoms[0].get_friction()) == pytest.approx(ROLLER_FRICTION, abs=1e-4)
        assert float(sim.car.get_link("base_link").geoms[0].get_friction()) == pytest.approx(CHASSIS_FRICTION, abs=1e-4)

        fr_omegas: list[float] = []
        rolls: list[float] = [s0.roll]
        ays: list[float] = []
        speeds: list[float] = []

        for _ in range(350):
            st = sim.step(pwm_duty=0.65, brake_en=True)
            assert not is_course_out(st), f"Unexpected course-out at t={st.sim_time:.2f}s"
            r_vel = sim.car.get_dofs_velocity(dofs_idx_local=sim.roller_dofs).cpu().numpy()
            fr_omegas.append(abs(float(r_vel[1])))
            rolls.append(abs(st.roll))
            ays.append(st.imu_ay)
            speeds.append(st.wheel_speed)

        max_fr_omega = max(fr_omegas)
        mean_fr_omega = float(np.mean(fr_omegas))
        max_roll = max(rolls)
        ay_drms = float(np.sqrt(np.mean(np.diff(np.array(ays)) ** 2)))
        print(
            f"[T2-4 rollers] mean_spd={np.mean(speeds):.3f}m/s fr_max_omega={max_fr_omega:.1f}rad/s "
            f"fr_mean_omega={mean_fr_omega:.1f}rad/s max|roll|={max_roll:.3f} ay_drms={ay_drms:.2f}"
        )
        assert max_roll < 0.15, f"Excessive body roll on corner impact: {max_roll:.3f} rad"
        assert max_fr_omega > 100.0, f"Expected fr_roller spin > 100 rad/s, got {max_fr_omega:.1f}"
        assert mean_fr_omega > 80.0, f"Expected sustained fr_roller spin > 80 rad/s, got {mean_fr_omega:.1f}"
    finally:
        sim.close()
