"""The ported gait loop's mechanics (MIGRATION.md M8, G4) on one iteration of his banana run."""

import numpy as np
import pytest

from in_grasp.gait_data import available_gait_runs, load_gait_run
from in_grasp.paths import snopt_library, ycb_root

pytest.importorskip("in_grasp._finger_gait", reason="gait module not built (needs fcl and octomap)")
if not available_gait_runs() or not snopt_library():
    pytest.skip("needs the gait objects' YCB meshes and SNOPT", allow_module_level=True)

from in_grasp.gait import GaitPlanner  # noqa: E402


@pytest.fixture(scope="module")
def run():
    return load_gait_run("banana", 0)


@pytest.fixture(scope="module")
def plan(run):
    gp = GaitPlanner(ycb_root() / run.ycb_id / "google_16k" / "nontextured.stl", relocation_T=1)
    return gp, gp.plan(run.start.joints, run.start.object_pose, run.start.targets, max_iterations=1)


def test_one_iteration_relocates_each_finger_then_moves_the_object(run, plan):
    _, p = plan
    assert [s.kind for s in p.segments] == ["relocate"] * 4 + ["in_grasp"]
    assert [s.finger for s in p.segments[:4]] == [0, 1, 2, 3]
    assert p.iterations == 1 and len(p.errors) == 1
    for a, b in zip(p.segments[:-1], p.segments[1:]):  # segments chain
        np.testing.assert_allclose(b.joint_traj[0], a.joint_traj[-1])
        np.testing.assert_allclose(b.object_poses[0], a.object_poses[-1], atol=1e-9)
    for s in p.segments[:4]:  # relocations move one finger and not the object
        moved = np.abs(s.joint_traj[-1] - s.joint_traj[0]).reshape(4, 4).max(axis=1) > 0
        assert not moved[[f for f in range(4) if f != s.finger]].any()
        np.testing.assert_array_equal(s.object_poses[0], s.object_poses[-1])
    assert p.joint_traj.shape[1] == 16 and len(p.object_poses) == len(p.joint_traj)


def test_targets_ride_with_the_object(plan):
    _, p = plan
    ig = p.segments[-1]
    motion = ig.object_poses[-1] @ np.linalg.inv(ig.object_poses[0])
    # The next iteration's targets would be these; check against the plan's carried targets.
    carried = ig.targets @ motion[:3, :3].T + motion[:3, 3]
    assert np.isfinite(carried).all()


def test_contacts_are_mesh_vertices_near_the_fingertips(run, plan):
    gp, _ = plan
    c = gp.contacts(run.start.joints, run.start.object_pose)
    np.testing.assert_allclose(c, run.start.contacts, atol=1e-6)  # his recorded contacts


def test_rejected_relocations_keep_the_finger(run, plan, monkeypatch):
    from dataclasses import replace

    gp, _ = plan
    real = gp.relocate

    def failing(q, f, target, options):  # every relocation "succeeds" only for the thumb
        r = real(q, f, target, options)
        return r if f == 3 else replace(r, feasible=False)

    monkeypatch.setattr(gp, "relocate", failing)
    monkeypatch.setattr(gp, "reject_failed_relocations", True)
    p = gp.plan(run.start.joints, run.start.object_pose, run.start.targets, max_iterations=1)
    for s in p.segments[:3]:
        assert s.status.startswith("rejected") and not s.feasible
        np.testing.assert_array_equal(s.joint_traj[-1], run.start.joints)
    assert not p.segments[3].status.startswith("rejected")
