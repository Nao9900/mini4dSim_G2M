"""Binary packet protocol for strict lockstep co-simulation."""

from dataclasses import dataclass
import socket
import struct

CMD_STRUCT = struct.Struct("<3d")
STATE_STRUCT = struct.Struct("<8d")
RESET_STEP_ID = -1.0


@dataclass(frozen=True)
class CommandPacket:
    """Control command sent from Simulink to Genesis."""

    step_id: float
    cmd_left: float
    cmd_right: float


@dataclass(frozen=True)
class StatePacket:
    """Vehicle state returned from Genesis to Simulink."""

    sim_time: float
    pos_x: float
    pos_y: float
    pos_z: float
    yaw: float
    vel_x: float
    vel_y: float
    yaw_rate: float


def pack_command(packet: CommandPacket) -> bytes:
    """Serialize a CommandPacket into 24 little-endian bytes."""
    return CMD_STRUCT.pack(packet.step_id, packet.cmd_left, packet.cmd_right)


def unpack_command(data: bytes) -> CommandPacket:
    """Deserialize 24 bytes into a CommandPacket."""
    if len(data) != CMD_STRUCT.size:
        raise ValueError(f"Expected {CMD_STRUCT.size} bytes for command, got {len(data)}")
    step_id, cmd_left, cmd_right = CMD_STRUCT.unpack(data)
    return CommandPacket(step_id=step_id, cmd_left=cmd_left, cmd_right=cmd_right)


def pack_state(packet: StatePacket) -> bytes:
    """Serialize a StatePacket into 64 little-endian bytes."""
    return STATE_STRUCT.pack(
        packet.sim_time,
        packet.pos_x,
        packet.pos_y,
        packet.pos_z,
        packet.yaw,
        packet.vel_x,
        packet.vel_y,
        packet.yaw_rate,
    )


def unpack_state(data: bytes) -> StatePacket:
    """Deserialize 64 bytes into a StatePacket."""
    if len(data) != STATE_STRUCT.size:
        raise ValueError(f"Expected {STATE_STRUCT.size} bytes for state, got {len(data)}")
    (
        sim_time,
        pos_x,
        pos_y,
        pos_z,
        yaw,
        vel_x,
        vel_y,
        yaw_rate,
    ) = STATE_STRUCT.unpack(data)
    return StatePacket(
        sim_time=sim_time,
        pos_x=pos_x,
        pos_y=pos_y,
        pos_z=pos_z,
        yaw=yaw,
        vel_x=vel_x,
        vel_y=vel_y,
        yaw_rate=yaw_rate,
    )


def recv_exact(sock: socket.socket, nbytes: int) -> bytes:
    """Receive exactly nbytes from a TCP socket, raising ConnectionError on EOF."""
    chunks: list[bytes] = []
    remaining = nbytes
    while remaining > 0:
        chunk = sock.recv(remaining)
        if not chunk:
            raise ConnectionError("Socket closed before receiving expected bytes")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)
