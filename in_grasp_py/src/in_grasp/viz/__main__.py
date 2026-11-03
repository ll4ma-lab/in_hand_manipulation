"""viser apps for the in-grasp planner: the live planner demo (default), the replay viewer or the
finger-gaiting viewer."""

import argparse

from ..data import REPLAY_METHODS
from ..planner import DEFAULT_VARIANT, VARIANTS


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m in_grasp.viz", description=__doc__)
    parser.add_argument("--replay", action="store_true", help="replay stored trajectories instead of planning")
    parser.add_argument("--gait", action="store_true", help="finger gaiting: Bala's recorded regrasps, or plan them")
    parser.add_argument("--run", default=None, help="gait: initial run, e.g. banana_0")
    parser.add_argument("--variant", choices=VARIANTS, default=DEFAULT_VARIANT, help="live: method variant")
    parser.add_argument("--goal", type=int, default=0, help="live: initial benchmark goal row (0-99)")
    parser.add_argument("--method", choices=REPLAY_METHODS, default="relaxed-rigidity", help="replay: method")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8090)
    args = parser.parse_args()

    if args.gait:
        from .gait import run_gait

        run_gait(host=args.host, port=args.port, run=args.run)
    elif args.replay:
        from .replay import run_replay

        run_replay(host=args.host, port=args.port, method=args.method)
    else:
        from .live import run_live

        run_live(host=args.host, port=args.port, variant=args.variant, goal_row=args.goal)


if __name__ == "__main__":
    main()
