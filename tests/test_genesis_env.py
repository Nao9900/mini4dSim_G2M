"""Genesis + CUDA + simple_cart URDF smoke test (T1)."""

import math

import pytest
import torch

from mini4dsim.sim.cart_sim import CartSimCore


def test_cuda_rtx5060_available() -> None:
    assert torch.cuda.is_available(), "CUDA must be available with PyTorch cu128"
    gpu_name = torch.cuda.get_device_name(0)
    assert "5060" in gpu_name or "NVIDIA" in gpu_name
    probe = torch.ones(4, device="cuda") + 1.0
    assert probe.tolist() == [2.0, 2.0, 2.0, 2.0]


def test_genesis_cart_step_and_reset() -> None:
    sim = CartSimCore(dt=0.01, show_viewer=False, backend="cuda")
    try:
        s0 = sim.reset()
        assert s0.sim_time == pytest.approx(0.0, abs=1e-9)

        state = s0
        for _ in range(30):
            state = sim.step(cmd_left=30.0, cmd_right=30.0)

        values = [
            state.sim_time,
            state.pos_x,
            state.pos_y,
            state.pos_z,
            state.yaw,
            state.vel_x,
            state.vel_y,
            state.yaw_rate,
        ]
        assert all(math.isfinite(v) for v in values), f"Non-finite state: {state}"
        assert state.sim_time == pytest.approx(0.30, abs=1e-6)
        assert state.vel_x > 0.1, f"Expected forward velocity > 0.1 m/s, got {state.vel_x}"
        assert state.pos_x > 0.01, f"Expected forward displacement > 0.01 m, got {state.pos_x}"

        s_reset = sim.reset()
        assert s_reset.sim_time == pytest.approx(0.0, abs=1e-9)
        assert abs(s_reset.pos_x) < 1e-3
    finally:
        sim.close()
