"""Unit tests for binary lockstep packet protocol (T2)."""

import socket
import threading

import pytest

from mini4dsim.bridge.protocol import (
    CMD_STRUCT,
    RESET_STEP_ID,
    STATE_STRUCT,
    CommandPacket,
    StatePacket,
    pack_command,
    pack_state,
    recv_exact,
    unpack_command,
    unpack_state,
)


def test_command_packet_roundtrip() -> None:
    cmd = CommandPacket(step_id=42.0, cmd_left=33.33, cmd_right=-12.5)
    raw = pack_command(cmd)
    assert len(raw) == 24
    assert CMD_STRUCT.size == 24
    decoded = unpack_command(raw)
    assert decoded == cmd


def test_reset_command_constant() -> None:
    assert RESET_STEP_ID == -1.0
    raw = pack_command(CommandPacket(step_id=RESET_STEP_ID, cmd_left=0.0, cmd_right=0.0))
    decoded = unpack_command(raw)
    assert decoded.step_id == -1.0


def test_state_packet_roundtrip() -> None:
    state = StatePacket(
        sim_time=1.25,
        pos_x=0.8,
        pos_y=-0.1,
        pos_z=0.045,
        yaw=0.25,
        vel_x=1.05,
        vel_y=0.02,
        yaw_rate=-0.15,
    )
    raw = pack_state(state)
    assert len(raw) == 64
    assert STATE_STRUCT.size == 64
    decoded = unpack_state(raw)
    assert decoded == state


def test_unpack_size_validation() -> None:
    with pytest.raises(ValueError):
        unpack_command(b"short")
    with pytest.raises(ValueError):
        unpack_state(b"short")


def test_recv_exact_handles_fragmentation_and_eof() -> None:
    s1, s2 = socket.socketpair() if hasattr(socket, "socketpair") else _tcp_socketpair()
    try:
        payload = pack_state(StatePacket(0.1, 1.0, 2.0, 3.0, 0.4, 0.5, 0.6, 0.7))

        def sender() -> None:
            s2.sendall(payload[:20])
            s2.sendall(payload[20:])
            s2.close()

        t = threading.Thread(target=sender, daemon=True)
        t.start()
        received = recv_exact(s1, STATE_STRUCT.size)
        assert received == payload
        with pytest.raises(ConnectionError):
            recv_exact(s1, 1)
        t.join(timeout=2.0)
    finally:
        s1.close()
        s2.close()


def _tcp_socketpair() -> tuple[socket.socket, socket.socket]:
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    c1 = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    c1.connect(srv.getsockname())
    c2, _ = srv.accept()
    srv.close()
    return c1, c2
