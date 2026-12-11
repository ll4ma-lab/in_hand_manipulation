"""YAML settings for the in-grasp planner and the grasp generator (Lightning Grasp).

The shipped files in ``in_grasp/configs/`` are the defaults; edit them, or keep your own file with just the
keys you change and pass it in (it is merged over the defaults, section by section):

    uv run in-grasp-demo --planner-config my_planner.yaml --grasp-config my_grasps.yaml
    uv run in-grasp-grasps --config my_grasps.yaml --objects benchmark
    uv run in-grasp-demo --print-config            # the effective settings

    from in_grasp.config import PlannerSettings, GraspSettings
    s = PlannerSettings.load("my_planner.yaml")
    planner = Planner.from_settings(s)
    result = planner.plan(grasps.request(i, goal, **s.request_kwargs()), s.solver_options(planner.has_snopt))
    lg = LightningGrasp(settings=GraspSettings.load("my_grasps.yaml"))

An unknown key or a value of the wrong type is an error naming the file and the key.
"""

from __future__ import annotations

import copy
import dataclasses
import typing
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any, Optional

import yaml

from .paths import snopt_library
from .planner import (
    CONSTRAINT_TOL,
    DRIFT_LIMITED_VARIANTS,
    PRESETS,
    VARIANTS,
    SolverOptions,
    drift_limit,
    wr_for_drift,
)

CONFIG_DIR = Path(__file__).resolve().parent / "configs"
PLANNER_YAML = CONFIG_DIR / "planner.yaml"  # the grasp demo's
PLANNER_BALA_YAML = CONFIG_DIR / "planner_bala.yaml"  # Bala's settings: the benchmark demo's
GRASPS_YAML = CONFIG_DIR / "grasps.yaml"
WEIGHT_NAMES = ("wo", "wr", "wd", "wi", "vel_limit")  # the order of Request.weights
SEEDS = ("rigid_ik", "two_stage")
SOLVERS = ("auto", "snopt", "ipopt")


class ConfigError(ValueError):
    pass


# ---------------- loading ----------------
def _read(path: Path) -> dict:
    try:
        data = yaml.safe_load(Path(path).read_text())
    except yaml.YAMLError as e:
        raise ConfigError(f"{path}: not valid YAML: {e}") from None
    if data is None:
        return {}
    if not isinstance(data, dict):
        raise ConfigError(f"{path}: expected a mapping of settings at the top level")
    return data


def _merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in over.items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else copy.deepcopy(v)
    return out


def _err(file: str, key: str, msg: str) -> ConfigError:
    return ConfigError(f"{file}: {key}: {msg}" if key else f"{file}: {msg}")


def _convert(tp, value, file: str, key: str):
    origin = typing.get_origin(tp)
    if origin is typing.Union:  # Optional[X]
        args = [a for a in typing.get_args(tp) if a is not type(None)]
        return None if value is None else _convert(args[0], value, file, key)
    if dataclasses.is_dataclass(tp):
        return _build(tp, value, file, key)
    if origin is tuple:
        item = typing.get_args(tp)[0]
        n = len(typing.get_args(tp))
        if not isinstance(value, (list, tuple)) or len(value) != n:
            raise _err(file, key, f"expected a list of {n} numbers, got {value!r}")
        return tuple(_convert(item, v, file, key) for v in value)
    if tp is bool:
        if not isinstance(value, bool):
            raise _err(file, key, f"expected true or false, got {value!r}")
        return value
    if tp is int:
        if isinstance(value, bool) or not isinstance(value, int):
            raise _err(file, key, f"expected an integer, got {value!r}")
        return value
    if tp is float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise _err(file, key, f"expected a number, got {value!r}")
        return float(value)
    if tp is str:
        if not isinstance(value, str):
            raise _err(file, key, f"expected text, got {value!r}")
        return value
    raise TypeError(f"unsupported settings type {tp}")


def _build(cls, data, file: str, key: str = ""):
    """``cls`` from ``data`` (every field required); errors name ``file`` and the key path."""
    if not isinstance(data, dict):
        raise _err(file, key, f"expected a mapping of settings, got {data!r}")
    hints = typing.get_type_hints(cls)
    names = [f.name for f in fields(cls)]
    unknown = sorted(set(data) - set(names))
    if unknown:
        raise _err(file, key, f"unknown setting(s) {', '.join(unknown)} (known here: {', '.join(names)})")
    missing = [n for n in names if n not in data]
    if missing:
        raise _err(file, key, f"missing setting(s) {', '.join(missing)}")
    obj = cls(**{n: _convert(hints[n], data[n], file, f"{key}.{n}" if key else n) for n in names})
    if hasattr(obj, "check"):
        obj.check(file)
    return obj


def _load(cls, defaults: Path, path: str | Path | None, base: str | Path | None = None):
    data = _read(defaults)
    label = str(defaults)
    for extra in (base, path):
        if extra is not None:
            data = _merge(data, _read(Path(extra).expanduser()))
            label = str(extra)
    return _build(cls, data, label)


def _plain(obj) -> Any:
    if dataclasses.is_dataclass(obj):
        return {f.name: _plain(getattr(obj, f.name)) for f in fields(obj)}
    if isinstance(obj, tuple):
        return [_plain(v) for v in obj]
    return obj


class _Dumper(yaml.SafeDumper):
    """Block style for sections, flow style for lists of numbers (``[0.05, 0.25]``)."""


_Dumper.add_representer(
    list, lambda d, v: d.represent_sequence("tag:yaml.org,2002:seq", v, flow_style=True)
)


class _Settings:
    def to_dict(self) -> dict:
        return _plain(self)

    def to_yaml(self, header: str = "") -> str:
        body = yaml.dump(self.to_dict(), Dumper=_Dumper, sort_keys=False, default_flow_style=False, width=100)
        return (header if header.endswith("\n") or not header else header + "\n") + body

    def save(self, path: str | Path, header: str = "") -> Path:
        path = Path(path).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(self.to_yaml(header))
        return path


# ---------------- planner ----------------
@dataclass(frozen=True)
class WeightOverrides:
    wo: Optional[float]
    wr: Optional[float]
    wd: Optional[float]
    wi: Optional[float]
    vel_limit: Optional[float]


@dataclass(frozen=True)
class SolverSettings:
    name: str
    max_iterations: int
    time_limit_s: float
    shift_inequalities: Optional[bool]

    def check(self, where: str) -> None:
        if self.name not in SOLVERS:
            raise ConfigError(f"{where}: solver.name: {self.name!r} is not one of {', '.join(SOLVERS)}")


@dataclass(frozen=True)
class ContactCheck:
    surface_gap_mm: float


@dataclass(frozen=True)
class ReachableGoal:
    thumb_step_rad: tuple[float, float]
    max_finger_residual_mm: float
    tries: int


@dataclass(frozen=True)
class PlannerSettings(_Settings):
    """``planner.yaml``; see that file for what each setting does."""

    variant: str
    preset: str
    finger_drift_limit_mm: Optional[float]
    weights: WeightOverrides
    T: int
    seed: str
    warm_start: bool
    solver: SolverSettings
    contact_check: ContactCheck
    reachable_goal: ReachableGoal

    @classmethod
    def load(cls, path: str | Path | None = None, base: str | Path | None = None) -> PlannerSettings:
        """The shipped ``planner.yaml``, then ``base`` and ``path`` (partial files) merged over it."""
        return _load(cls, PLANNER_YAML, path, base)

    @classmethod
    def bala(cls, path: str | Path | None = None) -> PlannerSettings:
        """Bala's settings (``planner_bala.yaml``), with ``path`` merged over them."""
        return cls.load(path, base=PLANNER_BALA_YAML)

    def check(self, where: str) -> None:
        if self.variant not in VARIANTS:
            raise ConfigError(f"{where}: variant: {self.variant!r} is not one of {', '.join(VARIANTS)}")
        if self.preset not in PRESETS:
            raise ConfigError(f"{where}: preset: {self.preset!r} is not one of {', '.join(PRESETS)}")
        if self.seed not in SEEDS:
            raise ConfigError(f"{where}: seed: {self.seed!r} is not one of {', '.join(SEEDS)}")
        if self.T < 1:
            raise ConfigError(f"{where}: T: must be at least 1")
        if self.finger_drift_limit_mm is not None:
            if self.finger_drift_limit_mm <= 0:
                raise ConfigError(f"{where}: finger_drift_limit_mm: must be positive (or null)")
            if self.weights.wr is not None:
                raise ConfigError(f"{where}: weights.wr and finger_drift_limit_mm both set wr; "
                                  "set finger_drift_limit_mm to null to give wr directly")
        lo, hi = self.reachable_goal.thumb_step_rad
        if not 0 < lo <= hi:
            raise ConfigError(f"{where}: reachable_goal.thumb_step_rad: expected [low, high] with 0 < low <= high")

    @property
    def limits_drift(self) -> bool:
        """Whether the drift limit applies (rr_const only: elsewhere wr weighs a cost)."""
        return self.finger_drift_limit_mm is not None and self.variant in DRIFT_LIMITED_VARIANTS

    def weights_list(self) -> list[float]:
        """``Request.weights``: the preset's, then the overrides, then wr from the drift limit."""
        w = dict(zip(WEIGHT_NAMES, PRESETS[self.preset]))
        w.update({k: v for k, v in _plain(self.weights).items() if v is not None})
        if self.limits_drift:
            w["wr"] = wr_for_drift(self.finger_drift_limit_mm * 1e-3)
        return [float(w[k]) for k in WEIGHT_NAMES]

    def effective_drift_limit_mm(self) -> float | None:
        """The drift limit the plans obey (mm), or None when the variant doesn't limit drift."""
        if self.variant not in DRIFT_LIMITED_VARIANTS:
            return None
        return drift_limit(self.weights_list()[1], CONSTRAINT_TOL) * 1e3

    def request_kwargs(self) -> dict:
        """``weights`` and ``T`` for :class:`~in_grasp.planner.Request` (or ``GraspSet.request``)."""
        return dict(weights=self.weights_list(), T=self.T)

    def solver_name(self, has_snopt: bool = True) -> str:
        if self.solver.name == "auto":
            return "snopt" if has_snopt and snopt_library() else "ipopt"
        return self.solver.name

    def solver_options(self, has_snopt: bool = True) -> SolverOptions:
        """``has_snopt``: whether the planner was built with SNOPT (``Planner.has_snopt``), for ``auto``."""
        return SolverOptions(
            solver=self.solver_name(has_snopt),
            time_limit=self.solver.time_limit_s,
            max_iterations=self.solver.max_iterations,
            shift_inequalities=self.solver.shift_inequalities,
        )


# ---------------- grasp generator ----------------
@dataclass(frozen=True)
class Synthesis:
    n_contact: int
    batch_outer: int
    batch_inner: int
    palm_contacts: bool
    mu: float
    seed: int


@dataclass(frozen=True)
class GraspFilter:
    keep: int
    max_contact_error_mm: float
    joint_limit_tolerance_rad: float
    dedupe_joint_rad: float
    dedupe_position_mm: float


@dataclass(frozen=True)
class Box:
    min: tuple[float, float, float]
    max: tuple[float, float, float]


@dataclass(frozen=True)
class LGHand:
    canonical_box: Box


@dataclass(frozen=True)
class GraspSettings(_Settings):
    """``grasps.yaml``; see that file for what each setting does."""

    synthesis: Synthesis
    filter: GraspFilter
    hand: LGHand
    timeout_s: float

    @classmethod
    def load(cls, path: str | Path | None = None) -> GraspSettings:
        """The shipped ``grasps.yaml``, with ``path`` (a partial file) merged over it."""
        return _load(cls, GRASPS_YAML, path)

    def check(self, where: str) -> None:
        if self.synthesis.n_contact not in (2, 3, 4):
            raise ConfigError(f"{where}: synthesis.n_contact: expected 2, 3 or 4")
        if self.filter.keep < 1:
            raise ConfigError(f"{where}: filter.keep: must be at least 1")
        if any(a >= b for a, b in zip(self.hand.canonical_box.min, self.hand.canonical_box.max)):
            raise ConfigError(f"{where}: hand.canonical_box: min must be below max on every axis")

    def params(self) -> dict:
        """The worker's flat parameters (``lg_worker.DEFAULTS`` keys)."""
        return dict(
            **_plain(self.synthesis),
            **_plain(self.filter),
            canonical_box_min=list(self.hand.canonical_box.min),
            canonical_box_max=list(self.hand.canonical_box.max),
        )

    def with_params(self, **params) -> GraspSettings:
        """A copy with some flat parameters (``params()`` keys) changed."""
        flat = self.params()
        unknown = sorted(set(params) - set(flat))
        if unknown:
            raise ValueError(f"unknown Lightning Grasp parameters {unknown} (known: {sorted(flat)})")
        flat.update(params)
        data = self.to_dict()
        for section in ("synthesis", "filter"):
            for k in data[section]:
                data[section][k] = flat[k]
        data["hand"]["canonical_box"] = {"min": list(flat["canonical_box_min"]),
                                         "max": list(flat["canonical_box_max"])}
        return _build(GraspSettings, data, "parameters")
