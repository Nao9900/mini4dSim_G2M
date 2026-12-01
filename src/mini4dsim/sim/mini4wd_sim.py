"""Genesis MA-chassis Mini 4WD simulation core on Tamiya 94893 Oval Circuit."""

from __future__ import annotations

import math
from pathlib import Path

import genesis as gs
import numpy as np

from mini4dsim.assets_gen.cad_oval_circuit import (
    CAD_INNER_LANE_Y,
    CAD_OUTER_LANE_Y,
    ensure_cad_oval_circuit,
)
from mini4dsim.assets_gen.oval_circuit import (
    R_IN_CENTER,
    R_OUT_CENTER,
    generate_oval_circuit,
)
from mini4dsim.bridge.mini4wd_protocol import Mini4wdStatePacket
from mini4dsim.sim.cart_sim import _ensure_genesis_initialized, _to_float_array
from mini4dsim.sim.motor_model import Mini4wdMotorModel

ASSETS_DIR = Path(__file__).resolve().parents[3] / "assets"
DEFAULT_CAR_URDF = ASSETS_DIR / "mini4wd_ma.urdf"
DEFAULT_COURSE_DIR = ASSETS_DIR / "courses"

WHEEL_JOINTS = ["fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint"]
ROLLER_JOINTS = ["fl_roller_joint", "fr_roller_joint", "rl_roller_joint", "rr_roller_joint"]
ROLLER_LINKS = ["fl_roller", "fr_roller", "rl_roller", "rr_roller"]
WHEEL_RADIUS_M = 0.013

ROLLER_FRICTION = 0.12
CHASSIS_FRICTION = 0.15
ROLLER_DAMPING = 1.0e-7
ROLLER_SOL_PARAMS = np.array([0.025, 1.3, 0.9, 0.95, 0.001, 0.5, 2.0], dtype=np.float32)


def _quat_wxyz_to_rot_and_rpy(quat: np.ndarray) -> tuple[np.ndarray, tuple[float, float, float]]:
    """Convert [w, x, y, z] quaternion to 3x3 rotation matrix and (roll, pitch, yaw)."""
    w, x, y, z = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
    rot = np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return rot, (roll, pitch, yaw)


def is_course_out(state: Mini4wdStatePacket) -> bool:
    """Return True if the Mini 4WD left the track, vaulted over the fence, or capsized."""
    if state.pos_z < 0.002 or state.pos_z > 0.158:
        return True
    if state.pos_y < 0.0 and state.pos_z > 0.042:
        return True
    if abs(state.roll) > 0.9 or abs(state.pitch) > 0.9:
        return True
    if abs(state.pos_x) > 1.12 or abs(state.pos_y) > 0.65:
        return True
    if abs(state.pos_x) <= 0.48:
        if abs(state.pos_y) < 0.34:
            return True
    else:
        cx = 0.48 if state.pos_x > 0.0 else -0.48
        r = math.hypot(state.pos_x - cx, state.pos_y)
        if r < 0.34 or r > 0.63:
            return True
    return False


class Mini4wdSimCore:
    """Fixed-step Genesis physics wrapper for MA-chassis Mini 4WD + 3D LC oval circuit."""

    def __init__(
        self,
        dt: float = 0.01,
        physics_subcycles: int = 1,
        show_viewer: bool = False,
        backend: str = "cuda",
        motor_preset: str = "torque_tuned",
        start_lane: str = "outer",
        course_mode: str = "cad",
        car_urdf_path: Path | None = None,
        course_dir: Path | None = None,
    ) -> None:
        self.dt = float(dt)
        self.physics_subcycles = max(1, int(physics_subcycles))
        self.sub_dt = self.dt / self.physics_subcycles
        self.show_viewer = bool(show_viewer)
        self.backend = backend
        self.course_mode = course_mode
        self.motor = Mini4wdMotorModel(motor_preset)

        self.car_urdf_path = Path(car_urdf_path) if car_urdf_path is not None else DEFAULT_CAR_URDF
        if not self.car_urdf_path.exists():
            raise FileNotFoundError(f"MA chassis URDF not found: {self.car_urdf_path}")

        self.course_dir = Path(course_dir) if course_dir is not None else DEFAULT_COURSE_DIR
        if course_mode == "cad":
            cad_meta = ensure_cad_oval_circuit(self.course_dir)
            visual_obj = cad_meta.visual_obj_path
            floor_urdf = cad_meta.floor_col_urdf_path
            walls_urdf = cad_meta.walls_col_urdf_path
            start_y = CAD_OUTER_LANE_Y if start_lane == "outer" else CAD_INNER_LANE_Y
        else:
            meta = generate_oval_circuit(self.course_dir)
            visual_obj = None
            floor_urdf = meta.floor_urdf_path
            walls_urdf = meta.walls_urdf_path
            start_y = -R_OUT_CENTER if start_lane == "outer" else -R_IN_CENTER

        self.start_pos = (-0.25, float(start_y), 0.0185)

        _ensure_genesis_initialized(backend)

        viewer_options = None
        if self.show_viewer:
            viewer_options = gs.options.ViewerOptions(
                camera_pos=(-0.70, -0.70, 0.75),
                camera_lookat=(0.0, 0.0, 0.03),
                camera_fov=45,
                refresh_rate=60,
                realtime_factor=None,
            )

        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(dt=self.sub_dt, substeps=8),
            viewer_options=viewer_options,
            show_viewer=self.show_viewer,
        )
        self.room_floor = self.scene.add_entity(
            gs.morphs.Plane(pos=(0.0, 0.0, -0.025)),
            material=gs.materials.Rigid(friction=0.6),
        )
        if visual_obj is not None:
            self.course_visual = self.scene.add_entity(
                gs.morphs.Mesh(
                    file=str(visual_obj),
                    fixed=True,
                    collision=False,
                    visualization=True,
                    decimate=False,
                    convexify=False,
                    watertighten=None,
                ),
            )
            self.floor = self.scene.add_entity(
                gs.morphs.URDF(file=str(floor_urdf), fixed=True, visualization=False, collision=True),
                material=gs.materials.Rigid(friction=0.70),
            )
            self.walls = self.scene.add_entity(
                gs.morphs.URDF(file=str(walls_urdf), fixed=True, visualization=False, collision=True),
                material=gs.materials.Rigid(friction=0.02),
            )
        else:
            self.course_visual = None
            self.floor = self.scene.add_entity(
                gs.morphs.URDF(file=str(floor_urdf), fixed=True),
                material=gs.materials.Rigid(friction=0.70),
            )
            self.walls = self.scene.add_entity(
                gs.morphs.URDF(file=str(walls_urdf), fixed=True),
                material=gs.materials.Rigid(friction=0.02),
            )
        self.car = self.scene.add_entity(
            gs.morphs.URDF(file=str(self.car_urdf_path), pos=self.start_pos),
            material=gs.materials.Rigid(friction=1.0),
        )
        self.scene.build()

        if self.show_viewer and getattr(self.scene, "viewer", None) is not None:
            self.scene.viewer.follow_entity(
                self.car,
                fixed_axis=(None, None, 0.75),
                smoothing=0.65,
                fix_orientation=False,
            )

        self.wheel_dofs = [int(self.car.get_joint(name).dofs_idx_local[0]) for name in WHEEL_JOINTS]
        self.roller_dofs = [int(self.car.get_joint(name).dofs_idx_local[0]) for name in ROLLER_JOINTS]
        self._configure_dofs()

        self.step_count = 0
        self._prev_vel_world = np.zeros(3, dtype=np.float64)
        self._last_motor_rpm = 0.0
        self._last_v_batt = self.motor.params.v_batt
        self._last_wheel_speed = 0.0
        self.reset()

    def _configure_dofs(self) -> None:
        """Disable internal PD springs/dampers and set realistic micro-scale joint armature."""
        nw = len(self.wheel_dofs)
        self.car.set_dofs_kp(np.zeros(nw, dtype=np.float32), dofs_idx_local=self.wheel_dofs)
        self.car.set_dofs_kv(np.zeros(nw, dtype=np.float32), dofs_idx_local=self.wheel_dofs)
        self.car.set_dofs_armature(np.full(nw, 1.0e-6, dtype=np.float32), dofs_idx_local=self.wheel_dofs)
        self.car.set_dofs_force_range(
            lower=np.full(nw, -0.5, dtype=np.float32),
            upper=np.full(nw, 0.5, dtype=np.float32),
            dofs_idx_local=self.wheel_dofs,
        )

        nr = len(self.roller_dofs)
        self.car.set_dofs_kp(np.zeros(nr, dtype=np.float32), dofs_idx_local=self.roller_dofs)
        self.car.set_dofs_kv(np.zeros(nr, dtype=np.float32), dofs_idx_local=self.roller_dofs)
        self.car.set_dofs_damping(np.full(nr, ROLLER_DAMPING, dtype=np.float32), dofs_idx_local=self.roller_dofs)
        self.car.set_dofs_armature(np.full(nr, 1.0e-7, dtype=np.float32), dofs_idx_local=self.roller_dofs)

        self._configure_contact_materials()

    def _configure_contact_materials(self) -> None:
        """Separate tire grip from low-friction rolling/sliding bumpers and compliant rollers."""
        for g in self.car.get_link("base_link").geoms:
            g.set_friction(CHASSIS_FRICTION)
        for name in ROLLER_LINKS:
            for g in self.car.get_link(name).geoms:
                g.set_friction(ROLLER_FRICTION)
                g.set_sol_params(ROLLER_SOL_PARAMS)

    def reset(self) -> Mini4wdStatePacket:
        """Reset Mini 4WD to start line at t=0."""
        self.scene.reset()
        self._configure_dofs()
        self.car.control_dofs_force(
            np.zeros(len(self.wheel_dofs), dtype=np.float32),
            dofs_idx_local=self.wheel_dofs,
        )
        self.step_count = 0
        self._prev_vel_world = np.zeros(3, dtype=np.float64)
        self._last_motor_rpm = 0.0
        self._last_v_batt = self.motor.params.v_batt
        self._last_wheel_speed = 0.0

        if self.show_viewer and getattr(self.scene, "viewer", None) is not None:
            try:
                self.scene.viewer.update_following()
            except Exception:
                pass
        return self._extract_state(update_prev_vel=False)

    def step(self, pwm_duty: float, brake_en: bool) -> Mini4wdStatePacket:
        """Run one outer control step (dt) with high-rate motor torque subcycles."""
        motor_rpm = 0.0
        v_batt = self.motor.params.v_batt
        wheel_omegas = np.zeros(4, dtype=np.float64)

        for _ in range(self.physics_subcycles):
            wheel_omegas = _to_float_array(self.car.get_dofs_velocity(dofs_idx_local=self.wheel_dofs))
            torques, motor_rpm, v_batt = self.motor.compute_wheel_torques(
                wheel_omegas=wheel_omegas,
                pwm_duty=pwm_duty,
                brake_en=brake_en,
            )
            self.car.control_dofs_force(torques, dofs_idx_local=self.wheel_dofs)
            self.scene.step()

        self._last_motor_rpm = motor_rpm
        self._last_v_batt = v_batt
        self._last_wheel_speed = float(np.mean(wheel_omegas)) * WHEEL_RADIUS_M
        self.step_count += 1
        return self._extract_state(update_prev_vel=True)

    def _extract_state(self, update_prev_vel: bool) -> Mini4wdStatePacket:
        """Read pose, velocity, and compute body-frame 6-axis IMU readings."""
        pos = _to_float_array(self.car.get_pos())
        quat = _to_float_array(self.car.get_quat())
        vel = _to_float_array(self.car.get_vel())
        ang = _to_float_array(self.car.get_ang())

        rot, (roll, pitch, yaw) = _quat_wxyz_to_rot_and_rpy(quat)
        if update_prev_vel:
            dv_dt = (vel - self._prev_vel_world) / self.dt
        else:
            dv_dt = np.zeros(3, dtype=np.float64)
        self._prev_vel_world = vel.copy()

        # Specific force measured by body-mounted IMU: a_world - g_world (g_world = [0, 0, -9.81])
        specific_force_world = dv_dt - np.array([0.0, 0.0, -9.81], dtype=np.float64)
        imu_acc = rot.T @ specific_force_world
        imu_gyro = rot.T @ ang

        return Mini4wdStatePacket(
            sim_time=self.step_count * self.dt,
            imu_ax=float(imu_acc[0]),
            imu_ay=float(imu_acc[1]),
            imu_az=float(imu_acc[2]),
            imu_gx=float(imu_gyro[0]),
            imu_gy=float(imu_gyro[1]),
            imu_gz=float(imu_gyro[2]),
            v_batt=float(self._last_v_batt),
            motor_rpm=float(self._last_motor_rpm),
            wheel_speed=float(self._last_wheel_speed),
            pos_x=float(pos[0]),
            pos_y=float(pos[1]),
            pos_z=float(pos[2]),
            roll=float(roll),
            pitch=float(pitch),
            yaw=float(yaw),
        )

    def close(self) -> None:
        """Clean up viewer/scene resources if available."""
        viewer = getattr(self.scene, "viewer", None)
        if viewer is not None and hasattr(viewer, "stop"):
            try:
                viewer.stop()
            except Exception:
                pass
