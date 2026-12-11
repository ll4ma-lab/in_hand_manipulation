"""YAML settings (in_grasp.config): the shipped files, partial overrides, validation, round trips, and the
command lines that take them."""

from __future__ import annotations

import ast
import dataclasses
import sys

import pytest
import yaml

from in_grasp.config import (
    GRASPS_YAML,
    PLANNER_BALA_YAML,
    PLANNER_YAML,
    ConfigError,
    GraspSettings,
    PlannerSettings,
)
from in_grasp.grasps import WORKER
from in_grasp.planner import PRESETS, SolverOptions, wr_for_drift


def _write(tmp_path, text, name="cfg.yaml"):
    path = tmp_path / name
    path.write_text(text)
    return path


# ---------------- the shipped files ----------------
def test_the_shipped_files_load():
    for path in (PLANNER_YAML, PLANNER_BALA_YAML, GRASPS_YAML):
        assert yaml.safe_load(path.read_text())  # plain YAML, readable by any tool
    s = PlannerSettings.load()
    assert s.variant == "rr_const" and s.finger_drift_limit_mm == 5.0 and s.seed == "rigid_ik"
    assert s.weights_list() == [*PRESETS["rr"][:1], wr_for_drift(0.005), *PRESETS["rr"][2:]]
    assert s.effective_drift_limit_mm() == pytest.approx(5.0)


def test_balas_settings_are_his():
    b = PlannerSettings.bala()
    assert b.weights_list() == list(PRESETS["rr"]) and b.T == 10 and b.seed == "two_stage"
    assert b.variant == "rr_const" and b.effective_drift_limit_mm() == pytest.approx(44.72, abs=0.01)
    assert b.request_kwargs() == dict(weights=list(PRESETS["rr"]), T=10)
    opts = b.solver_options(has_snopt=False)
    assert isinstance(opts, SolverOptions) and opts.solver == "ipopt" and opts.max_iterations == 500


def test_the_grasp_settings_match_the_worker_defaults():
    """lg_worker.py runs under Lightning Grasp's interpreter and can't import in_grasp, so it keeps its own
    DEFAULTS (for running it by hand); they must equal grasps.yaml."""
    tree = ast.parse(WORKER.read_text())
    node = next(n for n in tree.body if isinstance(n, ast.Assign) and n.targets[0].id == "DEFAULTS")
    worker_defaults = {kw.arg: ast.literal_eval(kw.value) for kw in node.value.keywords}
    assert worker_defaults == GraspSettings.load().params()


# ---------------- overrides and validation ----------------
def test_a_partial_file_merges_over_the_defaults(tmp_path):
    path = _write(tmp_path, "T: 15\nsolver:\n  time_limit_s: 5\nreachable_goal: {tries: 10}\n")
    s = PlannerSettings.load(path)
    base = PlannerSettings.load()
    assert s.T == 15 and s.solver.time_limit_s == 5.0 and s.solver.max_iterations == base.solver.max_iterations
    assert s.reachable_goal.tries == 10 and s.reachable_goal.thumb_step_rad == base.reachable_goal.thumb_step_rad
    assert dataclasses.replace(s, T=base.T, solver=base.solver, reachable_goal=base.reachable_goal) == base
    g = GraspSettings.load(_write(tmp_path, "filter: {keep: 40}\n", "g.yaml"))
    assert g.filter.keep == 40 and g.synthesis == GraspSettings.load().synthesis


def test_an_empty_file_changes_nothing(tmp_path):
    assert PlannerSettings.load(_write(tmp_path, "")) == PlannerSettings.load()


def test_a_bala_override(tmp_path):
    s = PlannerSettings.bala(_write(tmp_path, "T: 20\n"))
    assert s.T == 20 and s.seed == "two_stage" and s.finger_drift_limit_mm is None


@pytest.mark.parametrize("text, message", [
    ("wieghts: {}\n", "unknown setting(s) wieghts"),
    ("weights: {wx: 1}\n", "weights: unknown setting(s) wx"),
    ("T: ten\n", "T: expected an integer"),
    ("T: 2.5\n", "T: expected an integer"),
    ("T: 0\n", "T: must be at least 1"),
    ("warm_start: 1\n", "warm_start: expected true or false"),
    ("variant: rr_fast\n", "variant: 'rr_fast' is not one of"),
    ("preset: fast\n", "preset: 'fast' is not one of"),
    ("seed: random\n", "seed: 'random' is not one of"),
    ("solver: {name: cplex}\n", "solver.name: 'cplex' is not one of"),
    ("finger_drift_limit_mm: -1\n", "finger_drift_limit_mm: must be positive"),
    ("weights: {wr: 1.0}\n", "weights.wr and finger_drift_limit_mm both set wr"),
    ("reachable_goal: {thumb_step_rad: [0.3, 0.1]}\n", "thumb_step_rad: expected [low, high]"),
    ("reachable_goal: {thumb_step_rad: 0.2}\n", "thumb_step_rad: expected a list of 2 numbers"),
    ("- a list\n", "expected a mapping of settings at the top level"),
    ("T: [1\n", "not valid YAML"),
])
def test_bad_planner_files_are_rejected_naming_the_key(tmp_path, text, message):
    path = _write(tmp_path, text)
    with pytest.raises(ConfigError) as e:
        PlannerSettings.load(path)
    assert str(path) in str(e.value) and message in str(e.value)


def test_wr_can_be_given_when_the_drift_limit_is_off(tmp_path):
    s = PlannerSettings.load(_write(tmp_path, "finger_drift_limit_mm: null\nweights: {wr: 2.0}\n"))
    assert s.weights_list()[1] == 2.0 and s.effective_drift_limit_mm() == pytest.approx(7.07, abs=0.01)


def test_the_drift_limit_applies_to_rr_const_only(tmp_path):
    s = PlannerSettings.load(_write(tmp_path, "variant: rr_cost\n"))
    assert s.weights_list() == list(PRESETS["rr"]) and s.effective_drift_limit_mm() is None


@pytest.mark.parametrize("text, message", [
    ("synthesis: {n_contact: 5}\n", "synthesis.n_contact: expected 2, 3 or 4"),
    ("filter: {keep: 0}\n", "filter.keep: must be at least 1"),
    ("filter: {kepe: 10}\n", "filter: unknown setting(s) kepe"),
    ("hand: {canonical_box: {min: [0.2, 0, 0]}}\n", "hand.canonical_box: min must be below max"),
    ("hand: {canonical_box: {min: [0.2, 0]}}\n", "hand.canonical_box.min: expected a list of 3 numbers"),
])
def test_bad_grasp_files_are_rejected_naming_the_key(tmp_path, text, message):
    path = _write(tmp_path, text)
    with pytest.raises(ConfigError) as e:
        GraspSettings.load(path)
    assert message in str(e.value)


# ---------------- round trips ----------------
def test_settings_round_trip_through_yaml(tmp_path):
    for s in (PlannerSettings.load(), PlannerSettings.bala()):
        assert PlannerSettings.load(s.save(tmp_path / "p.yaml")) == s
    g = GraspSettings.load().with_params(keep=50, canonical_box_min=[0.07, -0.03, -0.06])
    assert GraspSettings.load(g.save(tmp_path / "g.yaml")) == g
    text = PlannerSettings.load().to_yaml()
    assert "weights:\n  wo: null" in text and "thumb_step_rad: [0.05, 0.25]" in text  # block style, lists inline


def test_grasp_params_overrides_are_checked():
    g = GraspSettings.load()
    assert g.with_params(n_contact=4).synthesis.n_contact == 4
    with pytest.raises(ValueError, match="unknown Lightning Grasp parameters"):
        g.with_params(colour="red")
    with pytest.raises(ConfigError, match="n_contact"):
        g.with_params(n_contact=7)


# ---------------- command lines ----------------
def test_in_grasp_grasps_takes_a_config_and_flags_win(tmp_path, capsys):
    from in_grasp.grasps.__main__ import main

    cfg = _write(tmp_path, "filter: {keep: 40, max_contact_error_mm: 2.0}\n")
    assert main(["--config", str(cfg), "--keep", "25", "--print-config"]) == 0
    printed = GraspSettings.load(_write(tmp_path, capsys.readouterr().out, "out.yaml"))
    assert printed.filter.keep == 25 and printed.filter.max_contact_error_mm == 2.0


def test_in_grasp_demo_prints_the_effective_settings(tmp_path, capsys, monkeypatch):
    from in_grasp.viz.__main__ import main

    cfg = _write(tmp_path, "finger_drift_limit_mm: 2.5\n")
    monkeypatch.setattr(sys, "argv", ["in-grasp-demo", "--planner-config", str(cfg), "--print-config"])
    main()
    planner_text, grasp_text = capsys.readouterr().out.split("# grasp generator settings")
    assert PlannerSettings.load(_write(tmp_path, planner_text, "p.yaml")).finger_drift_limit_mm == 2.5
    assert GraspSettings.load(_write(tmp_path, grasp_text, "g.yaml")) == GraspSettings.load()
    monkeypatch.setattr(sys, "argv", ["in-grasp-demo", "--benchmark", "--print-config"])
    main()
    assert PlannerSettings.load(_write(tmp_path, capsys.readouterr().out, "b.yaml")) == PlannerSettings.bala()


def test_in_grasp_demo_rejects_a_bad_config(tmp_path, monkeypatch, capsys):
    from in_grasp.viz.__main__ import main

    cfg = _write(tmp_path, "T: zero\n")
    monkeypatch.setattr(sys, "argv", ["in-grasp-demo", "--planner-config", str(cfg)])
    with pytest.raises(SystemExit):
        main()
    assert "T: expected an integer" in capsys.readouterr().err
