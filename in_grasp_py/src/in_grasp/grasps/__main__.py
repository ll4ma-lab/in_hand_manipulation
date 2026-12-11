"""Precompute Lightning Grasp grasps (Allegro V5) into the cache the grasp demo reads.

    uv run in-grasp-grasps --objects benchmark            # Bala's 10 objects
    uv run in-grasp-grasps --objects hand-sized           # the demo's whole catalogue
    uv run in-grasp-grasps --objects Apple 025_mug --n-contact 4
    uv run in-grasp-grasps --mesh ~/meshes/part.stl
    uv run in-grasp-grasps --config my_grasps.yaml --objects benchmark   # settings from a YAML file

Settings come from grasps.yaml (in_grasp/configs/), then --config (a partial file merged over it), then
any flags below; --print-config shows the result.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from ..objects import YCB_MESHES, ObjectEntry, catalog
from ..config import ConfigError, GraspSettings
from . import GraspGenerationError, LightningGrasp


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="in-grasp-grasps", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--objects", nargs="*", default=[],
                    help="'benchmark', 'hand-sized', or catalogue names (Apple, 025_mug, ...)")
    ap.add_argument("--mesh", action="append", default=[], help="a mesh file in metres (repeatable)")
    ap.add_argument("--force", action="store_true", help="regenerate cached objects")
    ap.add_argument("--config", type=Path, default=None, help="a grasps.yaml with the settings to change")
    ap.add_argument("--print-config", action="store_true", help="print the effective settings and exit")
    defaults = GraspSettings.load().params()
    for k, v in defaults.items():
        flag = f"--{k.replace('_', '-')}"
        if k == "seed":
            ap.add_argument(flag, type=int, default=None, help="default: the config's, or a fresh seed with --force")
        elif isinstance(v, bool):
            ap.add_argument(flag, action=argparse.BooleanOptionalAction, default=None)
        elif isinstance(v, list):
            ap.add_argument(flag, type=float, nargs=len(v), default=None, metavar=("X", "Y", "Z"))
        else:
            ap.add_argument(flag, type=type(v), default=None)
    a = ap.parse_args(argv)
    try:
        settings = GraspSettings.load(a.config)
        flags = {k: getattr(a, k) for k in defaults if getattr(a, k) is not None and k != "seed"}
        settings = settings.with_params(**flags)
    except (ConfigError, ValueError) as e:
        ap.error(str(e))
    if a.print_config:
        print(settings.to_yaml("# effective grasp generator settings"), end="")
        return 0

    entries: list[ObjectEntry] = []
    cat = {e.name: e for e in catalog()}
    by_id = {e.ycb_id: e for e in cat.values()}
    for name in a.objects:
        if name == "benchmark":
            entries += [cat[n] for n in YCB_MESHES if n in cat]
        elif name == "hand-sized":
            entries += list(cat.values())
        elif name in cat or name in by_id:
            entries.append(cat.get(name) or by_id[name])
        else:
            ap.error(f"unknown object {name!r} (are the YCB meshes downloaded? uv run in-grasp-fetch-ycb)")
    entries += [ObjectEntry.from_path(m) for m in a.mesh]
    if not entries:
        ap.error("nothing to do: give --objects and/or --mesh")

    params = {"seed": a.seed} if a.seed is not None else {}
    lg = LightningGrasp(settings=settings)
    failed = 0
    print(f"{'object':28s} {'grasps':>6s}  cache")
    try:
        for e in entries:
            try:
                gs = lg.generate(e.grasp_mesh, force=a.force, **params)
                m = gs.meta
                print(f"{e.name:28s} {len(gs):6d}  {gs.path}  ({m['n_raw']} raw, {m['seconds']:.1f} s)", flush=True)
            except GraspGenerationError as err:
                failed += 1
                print(f"{e.name:28s} {'-':>6s}  {err}", flush=True)
    finally:
        lg.close()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
