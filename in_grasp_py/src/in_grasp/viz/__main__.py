"""viser apps for the in-grasp planner: the grasp demo (default: Lightning Grasp grasps planned on the
Allegro V5), the benchmark demo (Bala's goals on his Allegro V4), the replay viewer, the
finger-gaiting viewer, the goal-pose search over an object's grasp library, or step 1 of a finger gait over that
library (a relaxed-rigidity move to a reachable pose with different contacts, then the contact switch).

Planner settings come from planner.yaml (the benchmark demo: planner_bala.yaml) and grasp generator
settings from grasps.yaml, in in_grasp/configs/; --planner-config and --grasp-config merge a file of your
own over them, and --print-config shows the result."""

import argparse
import sys
from pathlib import Path

from ..data import REPLAY_METHODS
from ..config import ConfigError, GraspSettings, PlannerSettings
from ..planner import VARIANTS


def main() -> None:
    parser = argparse.ArgumentParser(prog="in-grasp-demo", description=__doc__)
    parser.add_argument("--benchmark", action="store_true", help="Bala's benchmark goals (Allegro V4)")
    parser.add_argument("--replay", action="store_true", help="replay stored trajectories instead of planning")
    parser.add_argument("--gait", action="store_true", help="finger gaiting: Bala's recorded regrasps, or plan them")
    parser.add_argument("--goal-search", action="store_true",
                        help="goal-pose search: the grasps (3/4 fingertips, with or without the palm) whose object "
                             "pose is near a goal pose")
    parser.add_argument("--gait-step", action="store_true",
                        help="finger gaiting step 1: a relaxed-rigidity move to a library pose with different contacts, "
                             "then the contact switch")
    parser.add_argument("--object", default=None,
                        help="grasp demo, goal search, gait step: initial object (Apple, 025_mug, or a mesh file)")
    parser.add_argument("--run", default=None, help="gait: initial run, e.g. banana_0")
    parser.add_argument("--variant", choices=VARIANTS, default=None,
                        help="planner method variant (default: the planner config's)")
    parser.add_argument("--planner-config", type=Path, default=None,
                        help="planner settings to change (YAML, merged over planner.yaml or, with --benchmark, "
                             "planner_bala.yaml)")
    parser.add_argument("--grasp-config", type=Path, default=None,
                        help="grasp generator settings to change (YAML, merged over grasps.yaml)")
    parser.add_argument("--print-config", action="store_true", help="print the effective settings and exit")
    parser.add_argument("--goal", type=int, default=0, help="benchmark: initial goal row (0-99)")
    parser.add_argument("--method", choices=REPLAY_METHODS, default="relaxed-rigidity", help="replay: method")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8090)
    args = parser.parse_args()
    try:
        if args.benchmark:
            settings = PlannerSettings.bala(args.planner_config)
        else:
            settings = PlannerSettings.load(args.planner_config)
        grasp_settings = GraspSettings.load(args.grasp_config)
    except (ConfigError, OSError) as e:
        parser.error(str(e))
    if args.print_config:
        sys.stdout.write(settings.to_yaml("# planner settings"))
        if not args.benchmark:
            sys.stdout.write("\n" + grasp_settings.to_yaml("# grasp generator settings"))
        return

    if args.gait_step:
        from .gait_step import run_gait_step

        run_gait_step(host=args.host, port=args.port, object_name=args.object, settings=settings,
                      grasp_settings=grasp_settings)
    elif args.goal_search:
        from .goal_search import run_goal_search

        run_goal_search(host=args.host, port=args.port, object_name=args.object, grasp_settings=grasp_settings)
    elif args.gait:
        from .gait import run_gait

        run_gait(host=args.host, port=args.port, run=args.run)
    elif args.replay:
        from .replay import run_replay

        run_replay(host=args.host, port=args.port, method=args.method)
    elif args.benchmark:
        from .live import run_live

        run_live(host=args.host, port=args.port, variant=args.variant, goal_row=args.goal, settings=settings)
    else:
        from .grasp_demo import run_grasp_demo

        run_grasp_demo(host=args.host, port=args.port, variant=args.variant, object_name=args.object,
                       settings=settings, grasp_settings=grasp_settings)


if __name__ == "__main__":
    main()
