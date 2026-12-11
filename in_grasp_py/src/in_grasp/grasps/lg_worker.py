"""Lightning Grasp worker: fingertip grasps on the pipeline's hand (Allegro V5), for Bala's planner.

Runs under Lightning Grasp's own interpreter (Python 3.9, torch, CUDA), not in_grasp's, so it imports
only lygra, torch, numpy and trimesh. :mod:`in_grasp.grasps` starts it; by hand:

    cd ../lightning-grasp
    .venv/bin/python <in_grasp>/grasps/lg_worker.py --hand-urdf <in_grasp>/assets/allegro_v5/allegro_v5_right_b.urdf \\
        --mesh <ycb>/013_apple/google_16k/nontextured.stl --out /tmp/apple.npz
    .venv/bin/python <in_grasp>/grasps/lg_worker.py --hand-urdf ... --serve      # JSON lines on stdin/stdout

The hand is registered with Lightning Grasp from here (``RobotFactory.register``); the lightning-grasp
repo is not modified. Lightning Grasp reads the same URDF as the planner, so a grasp's ``q`` and
``object_pose`` (palm_link <- object, the mesh file's frame) are directly a planner request.

Kept grasps: the thumb tip in contact (Bala's methods move the object with the thumb), no palm contact
(unless asked for), force closure at ``mu``, joints within limits; near-duplicates removed; the best
``keep`` by Ferrari-Canny epsilon.

Parameters: in_grasp sends every one from its ``grasps.yaml`` (``in_grasp.config.GraspSettings.params()``);
``DEFAULTS`` mirrors the shipped file for running this script by hand (a test keeps them equal).
"""

from __future__ import annotations

import argparse
import gc
import hashlib
import json
import os
import subprocess
import sys
import time
import traceback
from pathlib import Path

import numpy as np

# urdfpy 0.0.22 (Lightning Grasp's URDF parser) parses <material><color> with np.float, which NumPy 1.24
# removed; Lightning Grasp's own URDFs have no colours, the V5's do.
for _alias, _type in (("float", float), ("int", int)):
    if not hasattr(np, _alias):
        setattr(np, _alias, _type)

LG_ROOT = Path(os.environ.get("LIGHTNING_GRASP_ROOT", Path.cwd())).resolve()
sys.path.insert(0, str(LG_ROOT))

import torch  # noqa: E402

from lygra.grasp_metrics import compute_metrics, extract_contacts  # noqa: E402
from lygra.pipeline.runner import prepare_object, prepare_robot, run_grasp_synthesis  # noqa: E402
from lygra.robot import RobotFactory  # noqa: E402
from lygra.robot.base import RobotInterface  # noqa: E402

PROTOCOL = 1
TIP_LINKS = ("link_3_0_tip", "link_7_0_tip", "link_11_0_tip", "link_15_0_tip")  # index, middle, ring, thumb
THUMB = 3
PALM = "palm_link"
DEFAULTS = dict(n_contact=3, batch_outer=128, batch_inner=128, palm_contacts=False, mu=0.5, seed=0, keep=200,
                max_contact_error_mm=3.0, joint_limit_tolerance_rad=1e-6, dedupe_joint_rad=0.05,
                dedupe_position_mm=3.0, canonical_box_min=[0.072, -0.03, -0.065],
                canonical_box_max=[0.122, 0.03, 0.015])


def _same_finger_pairs():
    """Links of one finger that aren't parent and child, and the palm vs each finger's first two links.

    The V5's collision geometry is its full meshes (Lightning Grasp uses their convex hulls), and the hulls
    of a link and its grandparent, or of the palm and a proximal link, overlap near their shared joint in
    ordinary poses. Lightning Grasp skips only parent-child pairs, so without these every grasp is
    rejected as a self-collision. Finger vs finger and palm vs the distal links stay checked.
    """
    pairs = []
    for f in range(4):
        chain = [f"link_{4 * f + j}_0" for j in range(4)] + [TIP_LINKS[f]]
        pairs += [(a, b) for i, a in enumerate(chain) for b in chain[i + 2:]]
        pairs += [(PALM, chain[0]), (PALM, chain[1])]
    return pairs


def make_hand_class(urdf: str, palm_contacts: bool, box_min=DEFAULTS["canonical_box_min"],
                    box_max=DEFAULTS["canonical_box_max"]):
    class AllegroV5Lab(RobotInterface):
        """The lab's Allegro V5 right hand (in_grasp's ALLEGRO_V5), palm_link as the base frame.

        palm_link sits at the finger end of the palm with fingers along +z and the palm facing +x (its
        front face is at x = 20 mm). The canonical box, where an object surface point is placed before the
        fingers search for contacts, is Lightning Grasp's V4 box moved with the fingertips: the V4 box
        spans x 80-130 mm, y +-30 mm, z +-40 mm, and the V5's mid-range fingertips sit 8 mm closer to the
        palm and 25 mm lower than the V4's (``hand.canonical_box`` in grasps.yaml).
        """

        def get_default_urdf_path(self):
            return urdf

        def get_canonical_space(self):
            return (np.array(box_min, dtype=np.float32), np.array(box_max, dtype=np.float32))

        def get_contact_field_config(self):
            config = {"type": "v1", "movable_link": {}, "static_link": {}}
            for link in TIP_LINKS:  # the tip caps; not their back (-z, toward the finger)
                config["movable_link"][link] = {"disabled_normal": [(np.array([0.0, 0.0, -1.0]), np.pi * 0.49999)]}
            if palm_contacts:  # the palm's front face
                config["static_link"][PALM] = {"allowed_normal": [(np.array([[1.0, 0.0, 0.0]]), np.pi * 0.25)]}
            return config

        def get_active_joints(self):
            return [f"joint_{i}_0" for i in range(16)]

        def get_base_link(self):
            return PALM

        def get_static_links(self):
            return [PALM]

        def get_mesh_scale(self):
            return 0.001  # the V5 STLs are in mm

        def get_white_list_pairs(self):
            return _same_finger_pairs()

    return AllegroV5Lab


def _git_commit(path: Path) -> str:
    try:
        return subprocess.run(["git", "-C", str(path), "rev-parse", "HEAD"], capture_output=True, text=True,
                              check=True).stdout.strip()
    except Exception:
        return "unknown"


def _sha256(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class Worker:
    def __init__(self, hand_urdf: str):
        self.hand_urdf = str(Path(hand_urdf).resolve())
        self.hand_sha = _sha256(self.hand_urdf)
        self.lg_commit = _git_commit(LG_ROOT)
        self._robots = {}

    def robot(self, palm_contacts: bool, box_min, box_max):
        key = (bool(palm_contacts), tuple(map(float, box_min)), tuple(map(float, box_max)))
        if key not in self._robots:
            name = f"allegro_v5_lab_{len(self._robots)}"
            RobotFactory.register(name, make_hand_class(self.hand_urdf, *key))
            self._robots[key] = prepare_robot(name)
        return self._robots[key]

    def generate(self, mesh: str, out: str, **params) -> dict:
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise ValueError(f"unknown parameters {sorted(unknown)}")
        p = {**DEFAULTS, **params}
        t0 = time.time()
        np.random.seed(int(p["seed"]))
        torch.manual_seed(int(p["seed"]))
        ctx = self.robot(bool(p["palm_contacts"]), p["canonical_box_min"], p["canonical_box_max"])
        obj = prepare_object(str(mesh))
        result = run_grasp_synthesis(ctx, obj, batch_size_outer=int(p["batch_outer"]),
                                     batch_size_inner=int(p["batch_inner"]), n_contact=int(p["n_contact"]))
        n_raw = int(result["q"].shape[0])
        kept = self._select(result, ctx, obj, p) if n_raw else None
        meta = dict(protocol=PROTOCOL, mesh=str(Path(mesh).resolve()), mesh_sha256=_sha256(mesh),
                    hand_urdf=self.hand_urdf, hand_sha256=self.hand_sha, lightning_grasp_commit=self.lg_commit,
                    params=p, n_raw=n_raw, seconds=round(time.time() - t0, 3),
                    created=time.strftime("%Y-%m-%dT%H:%M:%S"))
        arrays = kept if kept is not None else _empty(int(p["n_contact"]))
        del result, obj
        gc.collect()
        torch.cuda.empty_cache()
        Path(out).parent.mkdir(parents=True, exist_ok=True)
        tmp = str(out) + ".tmp.npz"
        np.savez_compressed(tmp, meta=np.array(json.dumps(meta)), **arrays)
        os.replace(tmp, out)
        free, total = torch.cuda.mem_get_info()
        return dict(ok=True, out=str(out), n_raw=n_raw, n_kept=int(len(arrays["q"])), seconds=meta["seconds"],
                    gpu_used_mb=int((total - free) / 2**20))

    def _select(self, result, ctx, obj, p) -> dict:
        contacts = extract_contacts(result, ctx, obj)
        metrics = compute_metrics(contacts, mu=float(p["mu"]), progress=False)
        np_ = lambda t: t.detach().cpu().numpy() if isinstance(t, torch.Tensor) else np.asarray(t)
        q = np_(result["q"]).astype(np.float64)
        lo, hi = ctx.tree.get_actuated_joint_limit()
        finger = np.array([[TIP_LINKS.index(n) if n in TIP_LINKS else -1 for n in row]
                           for row in contacts["finger_link_names"]])
        ok = (finger >= 0).all(1)
        ok &= (finger == THUMB).any(1)
        ok &= metrics["force_closure"]
        tol = float(p["joint_limit_tolerance_rad"])
        ok &= np.all((q >= lo - tol) & (q <= hi + tol), axis=1)
        ok &= contacts["contact_error_mm"] <= float(p["max_contact_error_mm"])
        if not p["palm_contacts"]:
            ok &= ~contacts["palm_found"]
        idx = np.where(ok)[0]
        idx = idx[np.argsort(-metrics["epsilon"][idx], kind="stable")]
        pose = np_(result["object_pose"]).astype(np.float64)
        chosen = []
        dq, dp = float(p["dedupe_joint_rad"]), float(p["dedupe_position_mm"]) * 1e-3
        for i in idx:  # greedy: drop grasps within dq (every joint) and dp (object position) of a better one
            if any(np.abs(q[i] - q[j]).max() < dq and np.linalg.norm(pose[i, :3, 3] - pose[j, :3, 3]) < dp
                   for j in chosen):
                continue
            chosen.append(i)
            if len(chosen) >= int(p["keep"]):
                break
        c = np.array(chosen, dtype=int)
        fingers = np.zeros((len(c), 4), dtype=bool)
        for row, i in enumerate(c):
            fingers[row, finger[i]] = True
        return dict(
            q=q[c], object_pose=pose[c], fingers=fingers, contact_finger=finger[c],
            contact_pos=contacts["finger_pos"][c].astype(np.float64),
            contact_normal=contacts["finger_normal"][c].astype(np.float64),
            palm_contact=contacts["palm_found"][c],
            epsilon=metrics["epsilon"][c], wrench_residual=metrics["wrench_residual"][c],
            joint_margin=metrics["joint_margin"][c], contact_error_mm=metrics["contact_error_mm"][c],
            com_offset_mm=metrics["com_offset_mm"][c],
        )


def _empty(n_contact: int) -> dict:
    z = lambda *s, dtype=np.float64: np.zeros((0, *s), dtype=dtype)
    return dict(q=z(16), object_pose=z(4, 4), fingers=z(4, dtype=bool), contact_finger=z(n_contact, dtype=int),
                contact_pos=z(n_contact, 3), contact_normal=z(n_contact, 3), palm_contact=z(dtype=bool),
                epsilon=z(), wrench_residual=z(), joint_margin=z(), contact_error_mm=z(), com_offset_mm=z())


def serve(worker: Worker) -> None:
    """JSON lines: {"mesh", "out", **params} -> {"ok", "out", "n_raw", "n_kept", "seconds"} | {"ok": false, "error"}.

    Lightning Grasp prints progress to stdout, so the protocol uses a duplicate of the original stdout and
    everything else (Python and C prints) goes to stderr.
    """
    proto = os.fdopen(os.dup(1), "w", buffering=1)
    os.dup2(2, 1)
    sys.stdout = sys.stderr
    proto.write(json.dumps(dict(ok=True, ready=True, protocol=PROTOCOL, hand_sha256=worker.hand_sha)) + "\n")
    for line in sys.stdin:
        if not line.strip():
            continue
        try:
            req = json.loads(line)
            reply = worker.generate(req.pop("mesh"), req.pop("out"), **req)
        except Exception as e:  # report and keep serving
            traceback.print_exc()
            reply = dict(ok=False, error=f"{type(e).__name__}: {e}")
        proto.write(json.dumps(reply) + "\n")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hand-urdf", required=True)
    ap.add_argument("--serve", action="store_true")
    ap.add_argument("--mesh")
    ap.add_argument("--out")
    for k, v in DEFAULTS.items():
        if isinstance(v, bool):
            ap.add_argument(f"--{k.replace('_', '-')}", action="store_true")
        elif isinstance(v, list):
            ap.add_argument(f"--{k.replace('_', '-')}", type=float, nargs=len(v), default=v)
        else:
            ap.add_argument(f"--{k.replace('_', '-')}", type=type(v), default=v)
    a = ap.parse_args()
    worker = Worker(a.hand_urdf)
    if a.serve:
        serve(worker)
        return
    if not (a.mesh and a.out):
        ap.error("--mesh and --out are required without --serve")
    print(json.dumps(worker.generate(a.mesh, a.out, **{k: getattr(a, k) for k in DEFAULTS})))


if __name__ == "__main__":
    main()
