"""Initial grasps from Lightning Grasp for the in-grasp planner, on the pipeline's hand (Allegro V5).

Lightning Grasp needs its own environment (Python 3.9, torch, CUDA), so it runs in a worker process
(``lg_worker.py``) under its interpreter. :class:`LightningGrasp` starts the worker on first use, keeps it
for later requests (the hand is prepared once, about 8 s), and caches each object's grasps on disk:

    from in_grasp.grasps import LightningGrasp
    lg = LightningGrasp()
    grasps = lg.cached(mesh) or lg.generate(mesh)        # a GraspSet
    request = grasps.request(grasps.order()[0], desired_pose)
    result = Planner().plan(request)

Where Lightning Grasp lives: ``$LIGHTNING_GRASP_ROOT`` (default ``../lightning-grasp`` next to this repo)
and ``$LIGHTNING_GRASP_PYTHON`` (default its ``.venv/bin/python``). The cache is
``<cache_root()>/grasps``; an entry is keyed by the mesh's and the hand URDF's contents and the settings
other than the seed, so it holds the latest set drawn for them (``generate(..., force=True)`` redraws).

Settings come from ``grasps.yaml`` (:class:`in_grasp.config.GraspSettings`): ``LightningGrasp(settings=
GraspSettings.load("my_grasps.yaml"))``; keyword overrides use its flat names (``GraspSettings.params()``),
e.g. ``lg.generate(mesh, n_contact=4)``.
"""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
import threading
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from ..config import GraspSettings
from ..hand import ALLEGRO_V5, FINGERS, HandSpec
from ..kinematics import THUMB
from ..paths import cache_root, lightning_python, lightning_root
from ..planner import Request

WORKER = Path(__file__).with_name("lg_worker.py")
SORT_KEYS = {
    "epsilon": "ε (Ferrari–Canny)",
    "contact_margin": "joint margin of the contact fingers",
    "joint_margin": "joint margin, all joints",
}


class GraspGenerationError(RuntimeError):
    pass


def _sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def object_stem(mesh: Path) -> str:
    """'…/013_apple/google_16k/nontextured.stl' -> '013_apple'; other files -> their stem."""
    mesh = Path(mesh)
    return mesh.parent.parent.name if mesh.parent.name == "google_16k" else mesh.stem


@dataclass
class GraspSet:
    """One object's grasps, best first by ε. ``q`` is in planner joint order and ``object_pose`` is the
    object (its mesh file's frame) in ``palm_link``, so grasp ``i`` is directly a planner request."""

    path: Path
    meta: dict
    q: np.ndarray  # (N, 16)
    object_pose: np.ndarray  # (N, 4, 4)
    fingers: np.ndarray  # (N, 4) bool, fingers in contact (always the thumb)
    contact_finger: np.ndarray  # (N, K) finger of each contact
    contact_pos: np.ndarray  # (N, K, 3) contact points on the object, palm_link
    contact_normal: np.ndarray  # (N, K, 3) inward object normals, palm_link
    palm_contact: np.ndarray | None = None  # (N,) bool, the palm touches the object (only with palm_contacts)
    metrics: dict[str, np.ndarray] = field(default_factory=dict)  # (N,) each

    def __post_init__(self) -> None:
        if self.palm_contact is None:
            self.palm_contact = np.zeros(len(self.q), dtype=bool)

    @classmethod
    def load(cls, path: str | Path, hand: HandSpec = ALLEGRO_V5) -> GraspSet:
        with np.load(path) as d:
            arrays = {k: d[k] for k in d.files}
        meta = json.loads(str(arrays.pop("meta")))
        core = {k: arrays.pop(k) for k in ("q", "object_pose", "fingers", "contact_finger", "contact_pos",
                                            "contact_normal")}
        palm = arrays.pop("palm_contact", None)
        gs = cls(Path(path), meta, **core, palm_contact=None if palm is None else palm.astype(bool), metrics=arrays)
        gs.metrics["contact_margin"] = gs._contact_margin(hand)
        return gs

    def _contact_margin(self, hand: HandSpec) -> np.ndarray:
        """Per grasp: the smallest distance of a contact finger's joint to its limit, as a fraction of the
        joint's range. The planner can only move the object as far as these joints have room."""
        from ..kinematics import HandModel

        if len(self.q) == 0:
            return np.zeros(0)
        h = HandModel(hand)
        frac = np.minimum(self.q - h.lower, h.upper - self.q) / (h.upper - h.lower)  # (N, 16)
        mask = np.repeat(self.fingers, 4, axis=1)
        return np.clip(np.where(mask, frac, np.inf).min(axis=1), 0.0, None)  # LG allows 1e-6 past a limit

    def __len__(self) -> int:
        return len(self.q)

    @property
    def object_name(self) -> str:
        return object_stem(Path(self.meta["mesh"]))

    def order(self, by: str = "epsilon") -> np.ndarray:
        """Grasp indices, best first by ``by`` (a key of SORT_KEYS; all are higher-is-better)."""
        return np.argsort(-np.asarray(self.metrics[by], dtype=float), kind="stable")

    def finger_names(self, i: int) -> list[str]:
        return [FINGERS[f] for f in range(4) if self.fingers[i, f]]

    def label(self, i: int) -> str:
        return f"#{i} ε {self.metrics['epsilon'][i]:.3f} · {'+'.join(self.finger_names(i))}"

    def request(self, i: int, desired_object_pose: np.ndarray, **kwargs) -> Request:
        """A planner request starting from grasp ``i`` (fingers: its contact fingers)."""
        fingers = [f for f in range(4) if self.fingers[i, f]]
        assert THUMB in fingers, "grasps always include the thumb"
        return Request(
            init_joints=self.q[i].copy(),
            object_pose=self.object_pose[i].copy(),
            desired_object_pose=np.asarray(desired_object_pose, dtype=float),
            fingers=kwargs.pop("fingers", fingers),
            **kwargs,
        )


class LightningGrasp:
    """Client for the Lightning Grasp worker, with an on-disk cache. Thread-safe (one request at a time)."""

    def __init__(
        self,
        hand: HandSpec = ALLEGRO_V5,
        root: str | Path | None = None,
        python: str | Path | None = None,
        cache_dir: str | Path | None = None,
        settings: GraspSettings | None = None,
    ):
        """``settings`` defaults to the shipped ``grasps.yaml``."""
        if hand is not ALLEGRO_V5:
            raise ValueError("the Lightning Grasp worker defines the Allegro V5 only (lg_worker.py)")
        self.hand = hand
        self.settings = settings if settings is not None else GraspSettings.load()
        self.root = Path(root) if root is not None else lightning_root()
        self.python = Path(python) if python is not None else lightning_python()
        self.cache_dir = Path(cache_dir) if cache_dir is not None else cache_root() / "grasps"
        self.log_path = cache_root() / "lightning" / "worker.log"
        self._hand_sha = _sha256(hand.urdf)
        self._proc: subprocess.Popen | None = None
        self._lock = threading.Lock()

    # ---------------- availability ----------------
    def unavailable_reason(self) -> str | None:
        """Why grasps can't be generated here (None if they can; cached ones always load)."""
        if not (self.root / "lygra").is_dir():
            return f"no Lightning Grasp checkout at {self.root} (set LIGHTNING_GRASP_ROOT)"
        if not self.python.is_file():
            return f"no Lightning Grasp interpreter at {self.python} (run `uv sync` in {self.root}, " \
                   "or set LIGHTNING_GRASP_PYTHON)"
        return None

    # ---------------- cache ----------------
    def params(self, **overrides) -> dict:
        """The worker's flat parameters: the settings, with ``overrides`` (same names) applied and checked."""
        return self.settings.with_params(**overrides).params()

    def cache_path(self, mesh: str | Path, **params) -> Path:
        mesh = Path(mesh)
        p = self.params(**params)
        p.pop("seed")  # a redraw replaces the entry
        phash = hashlib.sha256(json.dumps(p, sort_keys=True).encode()).hexdigest()[:8]
        return self.cache_dir / f"{object_stem(mesh)}-{_sha256(mesh)[:8]}-{self._hand_sha[:8]}-{phash}.npz"

    def cached(self, mesh: str | Path, **params) -> GraspSet | None:
        path = self.cache_path(mesh, **params)
        return GraspSet.load(path, self.hand) if path.is_file() else None

    # ---------------- generation ----------------
    def generate(self, mesh: str | Path, force: bool = False, timeout: float | None = None, **params) -> GraspSet:
        """Grasps for ``mesh``: from the cache unless ``force``, which draws a new set (with a new seed
        unless one is given) and replaces the cached one. ``timeout`` defaults to the settings'
        ``timeout_s``. Raises GraspGenerationError."""
        mesh = Path(mesh).resolve()
        timeout = float(self.settings.timeout_s if timeout is None else timeout)
        if force and "seed" not in params:
            params["seed"] = int.from_bytes(os.urandom(3), "little")
        path = self.cache_path(mesh, **params)
        if path.is_file() and not force:
            return GraspSet.load(path, self.hand)
        reason = self.unavailable_reason()
        if reason:
            raise GraspGenerationError(reason)
        reply = self._call(dict(mesh=str(mesh), out=str(path), **self.params(**params)), timeout)
        if not reply.get("ok"):
            if "CUDA" in str(reply.get("error")):  # the worker's CUDA context can't be trusted after this
                with self._lock:
                    self._kill()
            raise GraspGenerationError(f"Lightning Grasp failed: {reply.get('error')}")
        gs = GraspSet.load(path, self.hand)
        if len(gs) == 0:
            raise GraspGenerationError(
                f"Lightning Grasp found no usable grasps on {object_stem(mesh)} "
                f"({reply.get('n_raw', 0)} before filtering); try Regenerate or 4 fingers"
            )
        return gs

    def _call(self, request: dict, timeout: float) -> dict:
        with self._lock:
            for attempt in range(2):  # a worker that died is restarted once
                proc = self._worker(timeout)
                try:
                    proc.stdin.write(json.dumps(request) + "\n")
                    proc.stdin.flush()
                    line = self._readline(proc, timeout)
                except (BrokenPipeError, OSError):
                    line = ""
                if line:
                    return json.loads(line)
                self._kill()
                if attempt == 1:
                    raise GraspGenerationError(f"the Lightning Grasp worker died; see {self.log_path}:\n"
                                               + self._log_tail())
        raise AssertionError("unreachable")

    def _worker(self, timeout: float) -> subprocess.Popen:
        if self._proc is not None and self._proc.poll() is None:
            return self._proc
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        log = open(self.log_path, "a")
        env = {**os.environ, "LIGHTNING_GRASP_ROOT": str(self.root), "PYTHONUNBUFFERED": "1"}
        self._proc = subprocess.Popen(
            [str(self.python), str(WORKER), "--hand-urdf", str(self.hand.urdf), "--serve"],
            cwd=self.root, env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log, text=True,
        )
        log.close()
        line = self._readline(self._proc, timeout)
        if not line or not json.loads(line).get("ready"):
            self._kill()
            raise GraspGenerationError(f"the Lightning Grasp worker didn't start; see {self.log_path}:\n"
                                       + self._log_tail())
        return self._proc

    @staticmethod
    def _readline(proc: subprocess.Popen, timeout: float) -> str:
        out: list[str] = []
        t = threading.Thread(target=lambda: out.append(proc.stdout.readline()), daemon=True)
        t.start()
        t.join(timeout)
        if t.is_alive():
            proc.kill()
            raise GraspGenerationError(f"Lightning Grasp took longer than {timeout:.0f} s")
        return out[0] if out else ""

    def _log_tail(self, n: int = 15) -> str:
        try:
            return "\n".join(self.log_path.read_text(errors="replace").splitlines()[-n:])
        except OSError:
            return ""

    def _kill(self) -> None:
        if self._proc is not None:
            self._proc.kill()
            self._proc.wait()
            self._proc = None

    def close(self) -> None:
        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                self._proc.stdin.close()
                try:
                    self._proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    pass
            self._kill()

    def __del__(self) -> None:  # best effort; the worker also exits when its stdin closes
        try:
            self._kill()
        except Exception:
            pass
