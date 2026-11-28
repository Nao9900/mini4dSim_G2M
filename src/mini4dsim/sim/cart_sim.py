"""Genesis 4-wheel simple cart simulation core."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import genesis as gs
import numpy as np
import torch

from mini4dsim.bridge.protocol import StatePacket

DEFAULT_URDF_PATH = Path(__file__).resolve().parents[3] / "assets" / "simple_cart.urdf"
WHEEL_JOINTS = ["fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint"]

_GS_INITIALIZED = False


def _ensure_genesis_initialized(backend: str) -> None:
    """Initialize Genesis runtime once per process."""
    global _GS_INITIALIZED
    if _GS_INITIALIZED:
        return
    use_cuda = backend.lower() == "cuda" and torch.cuda.is_available()
    gs_backend = gs.cuda if use_cuda else gs.cpu
    gs.init(backend=gs_backend, logging_level="warning")
    _GS_INITIALIZED = True


def _to_float_array(value: Any) -> np.ndarray:
    """Convert a Genesis tensor/array output into a 1D float64 numpy array."""
    if hasattr(value, "detach"):
        arr = value.detach().cpu().numpy()
    else:
        arr = np.asarray(value)
    return np.asarray(arr, dtype=np.float64).reshape(-1)


def _quat_wxyz_to_yaw(quat: np.ndarray) -> float:
    """Extract yaw angle (rad) from quaternion ordered as [w, x, y, z]."""
    w, x, y, z = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class CartSimCore:
    """Fixed-step Genesis physics wrapper for the 4-wheel simple cart."""

    def __init__(
        self,
        dt: float = 0.01,
        show_viewer: bool = False,
        backend: str = "cuda",
        urdf_path: Path | None = None,
    ) -> None:
        self.dt = float(dt)
        self.show_viewer = bool(show_viewer)
        self.backend = backend
        self.urdf_path = Path(urdf_path) if urdf_path is not None else DEFAULT_URDF_PATH
        if not self.urdf_path.exists():
            raise FileNotFoundError(f"URDF not found: {self.urdf_path}")

        _ensure_genesis_initialized(backend)

        viewer_options = None
        if self.show_viewer:
            viewer_options = gs.options.ViewerOptions(
                camera_pos=(-1.0, -1.0, 0.9),
                camera_lookat=(0.0, 0.0, 0.05),
                camera_fov=45,
                refresh_rate=60,
                realtime_factor=None,
            )

        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(dt=self.dt, substeps=2),
            viewer_options=viewer_options,
            show_viewer=self.show_viewer,
        )
        self.plane = self.scene.add_entity(gs.morphs.Plane())
        self.cart = self.scene.add_entity(
            gs.morphs.URDF(file=str(self.urdf_path), pos=(0.0, 0.0, 0.048)),
        )
        self.scene.build()

        if self.show_viewer and getattr(self.scene, "viewer", None) is not None:
            self.scene.viewer.follow_entity(
                self.cart,
                fixed_axis=(None, None, 0.9),
                smoothing=0.6,
                fix_orientation=False,
            )

        self.wheel_dofs = [int(self.cart.get_joint(name).dofs_idx_local[0]) for name in WHEEL_JOINTS]
        self._configure_wheel_controller()

        self.step_count = 0
        self.reset()

    def _configure_wheel_controller(self) -> None:
        """Configure velocity-control PD gains for the 4 wheel DOFs."""
        n = len(self.wheel_dofs)
        self.cart.set_dofs_kp(np.zeros(n, dtype=np.float32), dofs_idx_local=self.wheel_dofs)
        self.cart.set_dofs_kv(np.full(n, 0.5, dtype=np.float32), dofs_idx_local=self.wheel_dofs)
        self.cart.set_dofs_force_range(
            lower=np.full(n, -3.0, dtype=np.float32),
            upper=np.full(n, 3.0, dtype=np.float32),
            dofs_idx_local=self.wheel_dofs,
        )

    def reset(self) -> StatePacket:
        """Reset simulation scene to initial pose and t=0."""
        self.scene.reset()
        self._configure_wheel_controller()
        self.cart.control_dofs_velocity(
            np.zeros(len(self.wheel_dofs), dtype=np.float32),
            dofs_idx_local=self.wheel_dofs,
        )
        self.step_count = 0
        if self.show_viewer and getattr(self.scene, "viewer", None) is not None:
            try:
                self.scene.viewer.update_following()
            except Exception:
                pass
        return self._extract_state()

    def step(self, cmd_left: float, cmd_right: float) -> StatePacket:
        """Apply left/right wheel angular velocity commands (rad/s) and step physics."""
        target_vel = np.array(
            [cmd_left, cmd_right, cmd_left, cmd_right],
            dtype=np.float32,
        )
        self.cart.control_dofs_velocity(target_vel, dofs_idx_local=self.wheel_dofs)
        self.scene.step()
        self.step_count += 1
        return self._extract_state()

    def _extract_state(self) -> StatePacket:
        """Read current rigid-body pose and velocity from Genesis."""
        pos = _to_float_array(self.cart.get_pos())
        quat = _to_float_array(self.cart.get_quat())
        vel = _to_float_array(self.cart.get_vel())
        ang = _to_float_array(self.cart.get_ang())

        return StatePacket(
            sim_time=self.step_count * self.dt,
            pos_x=float(pos[0]),
            pos_y=float(pos[1]),
            pos_z=float(pos[2]),
            yaw=_quat_wxyz_to_yaw(quat),
            vel_x=float(vel[0]),
            vel_y=float(vel[1]),
            yaw_rate=float(ang[2]),
        )

    def close(self) -> None:
        """Clean up viewer/scene resources if available."""
        viewer = getattr(self.scene, "viewer", None)
        if viewer is not None and hasattr(viewer, "stop"):
            try:
                viewer.stop()
            except Exception:
                pass
