"""Lockstep TCP integration test against real Genesis server subprocess (T3)."""

from __future__ import annotations

import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

from mini4dsim.bridge.protocol import (
    RESET_STEP_ID,
    STATE_STRUCT,
    CommandPacket,
    pack_command,
    recv_exact,
    unpack_state,
)

PROJECT_ROOT = Path(__file__).resolve().parents[1]
SERVER_SCRIPT = PROJECT_ROOT / "scripts" / "run_cart_server.py"


def _start_server() -> tuple[subprocess.Popen[str], str, int]:
    proc = subprocess.Popen(
        [
            sys.executable,
            "-u",
            str(SERVER_SCRIPT),
            "--headless",
            "--host",
            "127.0.0.1",
            "--port",
            "0",
            "--dt",
            "0.01",
            "--backend",
            "cuda",
        ],
        cwd=str(PROJECT_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    assert proc.stdout is not None
    lines: list[str] = []
    deadline = time.perf_counter() + 120.0
    while time.perf_counter() < deadline:
        line = proc.stdout.readline()
        if not line:
            if proc.poll() is not None:
                raise RuntimeError(
                    f"Server exited early with code {proc.returncode}; output:\n" + "\n".join(lines)
                )
            continue
        line = line.strip()
        lines.append(line)
        if line.startswith("READY "):
            host_port = line.split(" ", 1)[1]
            host, port_str = host_port.rsplit(":", 1)
            return proc, host, int(port_str)
    proc.kill()
    raise TimeoutError("Timed out waiting for Genesis server READY line; output:\n" + "\n".join(lines))


def test_tcp_lockstep_sync_and_reconnect() -> None:
    proc, host, port = _start_server()
    try:
        # 1. First client session: 100 lockstep ticks at dt=0.01s
        with socket.create_connection((host, port), timeout=5.0) as sock:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

            sock.sendall(pack_command(CommandPacket(RESET_STEP_ID, 0.0, 0.0)))
            s0 = unpack_state(recv_exact(sock, STATE_STRUCT.size))
            assert s0.sim_time == pytest.approx(0.0, abs=1e-9)

            step_times_ms: list[float] = []
            last_state = s0
            for k in range(100):
                t0 = time.perf_counter()
                sock.sendall(pack_command(CommandPacket(float(k), 33.33, 33.33)))
                last_state = unpack_state(recv_exact(sock, STATE_STRUCT.size))
                elapsed_ms = (time.perf_counter() - t0) * 1000.0
                if k > 0:  # exclude warmup JIT step
                    step_times_ms.append(elapsed_ms)

                expected_t = (k + 1) * 0.01
                assert abs(last_state.sim_time - expected_t) < 1e-6

            avg_ms = sum(step_times_ms) / len(step_times_ms)
            print(f"[T3] Mean lockstep roundtrip + Genesis step: {avg_ms:.3f} ms/step")
            assert last_state.vel_x > 0.2, f"Expected forward velocity, got {last_state.vel_x}"
            assert last_state.pos_x > 0.1, f"Expected forward position, got {last_state.pos_x}"
            assert avg_ms < 10.0, f"Step latency too slow for 100Hz real-time: {avg_ms:.3f} ms"

        # 2. Second client session: reconnect and verify clean reset
        with socket.create_connection((host, port), timeout=5.0) as sock2:
            sock2.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock2.sendall(pack_command(CommandPacket(RESET_STEP_ID, 0.0, 0.0)))
            s_re = unpack_state(recv_exact(sock2, STATE_STRUCT.size))
            assert s_re.sim_time == pytest.approx(0.0, abs=1e-9)
            assert abs(s_re.pos_x) < 1e-3
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.kill()
