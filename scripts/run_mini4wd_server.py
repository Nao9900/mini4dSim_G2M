"""CLI entrypoint for launching the Genesis Mini 4WD lockstep TCP server."""

from __future__ import annotations

import argparse
import logging
import signal
import sys

from mini4dsim.bridge.mini4wd_protocol import Mini4wdTcpLockstepBridge
from mini4dsim.sim.mini4wd_sim import Mini4wdSimCore
from mini4dsim.sim.motor_model import MOTOR_PRESETS


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run Genesis MA-chassis Mini 4WD simulator with TCP lockstep bridge.",
    )
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=5556, help="Bind TCP port (default: 5556)")
    parser.add_argument("--dt", type=float, default=0.01, help="Outer control step [s] (default: 0.01)")
    parser.add_argument(
        "--backend",
        choices=["cuda", "cpu"],
        default="cuda",
        help="Genesis compute backend (default: cuda)",
    )
    parser.add_argument(
        "--motor",
        choices=sorted(MOTOR_PRESETS),
        default="torque_tuned",
        help="Motor preset (default: torque_tuned)",
    )
    parser.add_argument(
        "--course",
        choices=["cad", "procedural"],
        default="cad",
        help="Course geometry source (default: cad)",
    )
    viewer_group = parser.add_mutually_exclusive_group()
    viewer_group.add_argument("--viewer", dest="viewer", action="store_true", help="Show 3D viewer (default)")
    viewer_group.add_argument("--headless", dest="viewer", action="store_false", help="Run headless")
    parser.set_defaults(viewer=True)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )
    args = parse_args(argv)

    sim = Mini4wdSimCore(
        dt=args.dt,
        show_viewer=args.viewer,
        backend=args.backend,
        motor_preset=args.motor,
        course_mode=args.course,
    )
    bridge = Mini4wdTcpLockstepBridge(sim_core=sim, host=args.host, port=args.port)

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
