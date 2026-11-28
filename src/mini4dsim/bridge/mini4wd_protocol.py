"""Binary packet protocol and TCP lockstep bridge for Mini 4WD simulation."""

from __future__ import annotations

from dataclasses import dataclass
import logging
import socket
import struct
import threading
from typing import Protocol

from mini4dsim.bridge.base import SimBridge
from mini4dsim.bridge.protocol import RESET_STEP_ID, recv_exact

logger = logging.getLogger(__name__)

M4WD_CMD_STRUCT = struct.Struct("<3d")    # 24 bytes: step_id, pwm_duty, brake_en
M4WD_STATE_STRUCT = struct.Struct("<16d") # 128 bytes


@dataclass(frozen=True)
class Mini4wdCommandPacket:
    """Control command sent from Simulink to Genesis Mini 4WD simulator."""

    step_id: float
    pwm_duty: float
    brake_en: float


@dataclass(frozen=True)
class Mini4wdStatePacket:
    """IMU, motor telemetry, and ground-truth pose returned from Genesis."""

    sim_time: float
    imu_ax: float
    imu_ay: float
    imu_az: float
    imu_gx: float
    imu_gy: float
    imu_gz: float
    v_batt: float
    motor_rpm: float
    wheel_speed: float
    pos_x: float
    pos_y: float
    pos_z: float
    roll: float
    pitch: float
    yaw: float


def pack_m4wd_command(packet: Mini4wdCommandPacket) -> bytes:
    """Serialize a Mini4wdCommandPacket into 24 little-endian bytes."""
    return M4WD_CMD_STRUCT.pack(packet.step_id, packet.pwm_duty, packet.brake_en)


def unpack_m4wd_command(data: bytes) -> Mini4wdCommandPacket:
    """Deserialize 24 bytes into a Mini4wdCommandPacket."""
    if len(data) != M4WD_CMD_STRUCT.size:
        raise ValueError(f"Expected {M4WD_CMD_STRUCT.size} bytes for m4wd command, got {len(data)}")
    step_id, pwm_duty, brake_en = M4WD_CMD_STRUCT.unpack(data)
    return Mini4wdCommandPacket(step_id=step_id, pwm_duty=pwm_duty, brake_en=brake_en)


def pack_m4wd_state(packet: Mini4wdStatePacket) -> bytes:
    """Serialize a Mini4wdStatePacket into 128 little-endian bytes."""
    return M4WD_STATE_STRUCT.pack(
        packet.sim_time,
        packet.imu_ax,
        packet.imu_ay,
        packet.imu_az,
        packet.imu_gx,
        packet.imu_gy,
        packet.imu_gz,
        packet.v_batt,
        packet.motor_rpm,
        packet.wheel_speed,
        packet.pos_x,
        packet.pos_y,
        packet.pos_z,
        packet.roll,
        packet.pitch,
        packet.yaw,
    )


def unpack_m4wd_state(data: bytes) -> Mini4wdStatePacket:
    """Deserialize 128 bytes into a Mini4wdStatePacket."""
    if len(data) != M4WD_STATE_STRUCT.size:
        raise ValueError(f"Expected {M4WD_STATE_STRUCT.size} bytes for m4wd state, got {len(data)}")
    vals = M4WD_STATE_STRUCT.unpack(data)
    return Mini4wdStatePacket(*vals)


class Mini4wdLockstepSim(Protocol):
    """Minimal simulator interface required by Mini4wdTcpLockstepBridge."""

    def reset(self) -> Mini4wdStatePacket:
        """Reset simulation state to t=0 and return initial Mini4wdStatePacket."""

    def step(self, pwm_duty: float, brake_en: bool) -> Mini4wdStatePacket:
        """Advance simulation by one fixed step and return Mini4wdStatePacket."""


class Mini4wdTcpLockstepBridge(SimBridge):
    """TCP_NODELAY lockstep server for Mini 4WD co-simulation."""

    def __init__(
        self,
        sim_core: Mini4wdLockstepSim,
        host: str = "127.0.0.1",
        port: int = 5556,
        client_timeout: float = 5.0,
    ) -> None:
        self.sim = sim_core
        self.host = host
        self.port = port
        self.client_timeout = client_timeout
        self._stop_event = threading.Event()

        self._server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._server_sock.bind((self.host, self.port))
        self._server_sock.listen(1)
        self._server_sock.settimeout(0.2)

    @property
    def bound_port(self) -> int:
        """Return actual bound TCP port."""
        return int(self._server_sock.getsockname()[1])

    def serve_forever(self) -> None:
        """Accept client connections sequentially until stopped."""
        try:
            while not self._stop_event.is_set():
                try:
                    client_sock, addr = self._server_sock.accept()
                except TimeoutError:
                    continue
                except OSError:
                    if self._stop_event.is_set():
                        break
                    raise

                logger.info("Mini4WD client connected from %s:%s", addr[0], addr[1])
                self._handle_client(client_sock)
                logger.info("Mini4WD client disconnected from %s:%s", addr[0], addr[1])
        finally:
            self._close_server_socket()

    def _handle_client(self, client_sock: socket.socket) -> None:
        try:
            client_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            client_sock.settimeout(self.client_timeout)
            while not self._stop_event.is_set():
                try:
                    raw = recv_exact(client_sock, M4WD_CMD_STRUCT.size)
                except (ConnectionError, TimeoutError, OSError):
                    break

                cmd = unpack_m4wd_command(raw)
                if cmd.step_id < 0 or cmd.step_id == RESET_STEP_ID:
                    state = self.sim.reset()
                else:
                    state = self.sim.step(cmd.pwm_duty, bool(cmd.brake_en >= 0.5))
                client_sock.sendall(pack_m4wd_state(state))
        finally:
            try:
                client_sock.close()
            except OSError:
                pass

    def stop(self) -> None:
        """Stop the server loop cleanly."""
        self._stop_event.set()
        self._close_server_socket()

    def _close_server_socket(self) -> None:
        try:
            self._server_sock.close()
        except OSError:
            pass
