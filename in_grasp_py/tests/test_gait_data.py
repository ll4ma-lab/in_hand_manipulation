"""Bala's recorded gait runs and their frames (MIGRATION.md M8, G0)."""

import numpy as np
import pytest
import trimesh

from in_grasp.hand import ALLEGRO_V4_BALA
from in_grasp.gait_data import (
    GAIT_OBJECTS,
    _load,
    _points,
    available_gait_runs,
    gait_input_path,
    gait_run_path,
    load_gait_input,
    load_gait_run,
)
from in_grasp.kinematics import HandModel
from in_grasp.paths import ycb_root

RUNS = available_gait_runs()
pytestmark = pytest.mark.skipif(len(RUNS) == 0, reason="YCB meshes for the gait objects not available")


@pytest.fixture(scope="module")
def runs():
    return [load_gait_run(obj, i) for obj, i in RUNS]


def test_the_usable_runs(runs):
    assert len(runs) == 20  # banana, mustard_bottle, soft_scrub, sugar_box x 5 (pringles' mesh is missing)
    for run in runs:
        kinds = [s.kind for s in run.steps]
        assert kinds[:5] == ["finger"] * 4 + ["in_grasp"], (run.obj, run.index)
        expected = [3, 2, 1, 0] if run.obj == "sugar_box" else [0, 1, 2, 3]
        assert run.finger_order == expected, (run.obj, run.index)


def test_recorded_contacts_are_fingertips_on_the_mesh(runs):
    """Our allegro.urdf FK puts the fingertip frames on the recorded contacts, and those lie on the
    YCB mesh at the recorded object pose: same hand model and frames as Bala's runs."""
    hand = HandModel(ALLEGRO_V4_BALA)
    tip_errors = []
    for run in runs:
        tips = hand.tip_transforms(run.start.joints)[:, :3, 3]
        tip_errors.extend(np.linalg.norm(tips - run.start.contacts, axis=1))
        mesh = trimesh.load(ycb_root() / run.ycb_id / "google_16k" / "nontextured.stl", force="mesh")
        inv = np.linalg.inv(run.start.object_pose)
        local = run.start.contacts @ inv[:3, :3].T + inv[:3, 3]
        assert np.abs(trimesh.proximity.signed_distance(mesh, local)).max() < 5e-4, (run.obj, run.index)
    tip_errors = np.array(tip_errors)
    assert np.median(tip_errors) < 5e-4 and tip_errors.max() < 6e-3


def test_balas_baseline(runs):
    """12 of the 20 runs stopped with every finger within 1 cm of its target."""
    assert sum(r.converged for r in runs) == 12
    for r in runs:
        if r.converged:
            assert r.final_errors.max() < 0.01, (r.obj, r.index)


ALL_RUNS = [(o, i) for o in GAIT_OBJECTS for i in range(10) if gait_run_path(o, i).exists()]


@pytest.mark.parametrize("obj,index", ALL_RUNS)
def test_targets_are_de_aliased(obj, index):
    """His loop stored one shared target list (the final targets) in every entry; the loader carries
    them back with the object, which reproduces the start targets his loop computed from its input
    file. mustard_bottle_1's input file (summary flattened) can't have produced its run."""
    run = load_gait_run(obj, index)
    raw = _load(gait_run_path(obj, index))
    recorded = [_points(e[2]) for e in raw[:-1]]
    assert all(np.array_equal(r, recorded[0]) for r in recorded)  # the aliasing
    states = [run.start] + [s.state for s in run.steps]
    np.testing.assert_allclose(states[-1].targets, recorded[0], atol=1e-12)
    for a, b in zip(states[:-1], states[1:]):  # targets ride with the object
        M = b.object_pose @ np.linalg.inv(a.object_pose)
        np.testing.assert_allclose(b.targets, a.targets @ M[:3, :3].T + M[:3, 3], atol=1e-9)
    if gait_input_path(obj, index).exists() and (obj, index) != ("mustard_bottle", 1):
        inp = load_gait_input(obj, index)
        np.testing.assert_allclose(run.start.targets, inp.targets, atol=1e-9)
        np.testing.assert_array_equal(run.start.joints, inp.joints)
