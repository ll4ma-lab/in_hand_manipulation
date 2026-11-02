"""viser viewer for the in-grasp planner (replay of stored trajectories for now)."""

import argparse

from ..data import REPLAY_METHODS


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m in_grasp.viz", description=__doc__)
    parser.add_argument(
        "--replay",
        action="store_true",
        help="replay stored trajectories (the only mode until the live planner lands in M4)",
    )
    parser.add_argument("--method", choices=REPLAY_METHODS, default="relaxed-rigidity")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()

    from .replay import run_replay

    run_replay(host=args.host, port=args.port, method=args.method)


if __name__ == "__main__":
    main()
