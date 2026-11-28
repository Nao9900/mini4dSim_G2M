"""CLI entrypoint for launching the Genesis cart lockstep TCP server."""

from __future__ import annotations

import argparse
import logging
import signal
import sys

from mini4dsim.bridge.tcp_bridge import TcpLockstepBridge
from mini4dsim.sim.cart_sim import CartSimCore


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run Genesis 4-wheel cart simulator with TCP lockstep bridge.",
    )
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=5555, help="Bind TCP port (default: 5555)")
    parser.add_argument("--dt", type=float, default=0.01, help="Fixed physics step [s] (default: 0.01)")
    parser.add_argument(
        "--backend",
        choices=["cuda", "cpu"],
        default="cuda",
        help="Genesis compute backend (default: cuda)",
    )
    viewer_group = parser.add_mutually_exclusive_group()
    viewer_group.add_argument(
        "--viewer",
        dest="viewer",
        action="store_true",
        help="Show 3D interactive viewer (default)",
    )
    viewer_group.add_argument(
        "--headless",
        dest="viewer",
        action="store_false",
        help="Run without GUI viewer",
    )
    parser.set_defaults(viewer=True)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )
    args = parse_args(argv)

    sim = CartSimCore(dt=args.dt, show_viewer=args.viewer, backend=args.backend)
    bridge = TcpLockstepBridge(sim_core=sim, host=args.host, port=args.port)

    def _handle_sig(_signum: int, _frame: object) -> None:
        bridge.stop()

    signal.signal(signal.SIGINT, _handle_sig)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _handle_sig)

    print(f"READY {args.host}:{bridge.bound_port}", flush=True)
    try:
        bridge.serve_forever()
    finally:
        bridge.stop()
        sim.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
