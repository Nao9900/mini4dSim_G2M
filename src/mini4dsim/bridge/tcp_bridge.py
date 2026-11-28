"""TCP lockstep bridge server using TCP_NODELAY for minimal latency."""

from __future__ import annotations

import logging
import socket
import threading
from typing import Protocol

from mini4dsim.bridge.base import SimBridge
from mini4dsim.bridge.protocol import (
    CMD_STRUCT,
    StatePacket,
    pack_state,
    recv_exact,
    unpack_command,
)

logger = logging.getLogger(__name__)


class LockstepSim(Protocol):
    """Minimal simulator interface required by TcpLockstepBridge."""

    def reset(self) -> StatePacket:
        """Reset simulation state to t=0 and return initial StatePacket."""

    def step(self, cmd_left: float, cmd_right: float) -> StatePacket:
        """Advance simulation by one fixed step and return StatePacket."""


class TcpLockstepBridge(SimBridge):
    """Single-client lockstep TCP server synchronizing external controllers with Genesis."""

    def __init__(
        self,
        sim_core: LockstepSim,
        host: str = "127.0.0.1",
        port: int = 5555,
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
        """Return actual bound TCP port (useful when initialized with port=0)."""
        return int(self._server_sock.getsockname()[1])

    def serve_forever(self) -> None:
        """Accept client connections sequentially and run lockstep loops until stopped."""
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

                logger.info("Client connected from %s:%s", addr[0], addr[1])
                self._handle_client(client_sock)
                logger.info("Client disconnected from %s:%s", addr[0], addr[1])
        finally:
            self._close_server_socket()

    def _handle_client(self, client_sock: socket.socket) -> None:
        """Process lockstep command/state packets for one connected client."""
        try:
            client_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            client_sock.settimeout(self.client_timeout)
            while not self._stop_event.is_set():
                try:
                    raw = recv_exact(client_sock, CMD_STRUCT.size)
                except (ConnectionError, TimeoutError, OSError):
                    break

                cmd = unpack_command(raw)
                if cmd.step_id < 0:
                    state = self.sim.reset()
                else:
                    state = self.sim.step(cmd.cmd_left, cmd.cmd_right)
                client_sock.sendall(pack_state(state))
        finally:
            try:
                client_sock.close()
            except OSError:
                pass

    def stop(self) -> None:
        """Stop the server loop and close the listening socket."""
        self._stop_event.set()
        self._close_server_socket()

    def _close_server_socket(self) -> None:
        try:
            self._server_sock.close()
        except OSError:
            pass
