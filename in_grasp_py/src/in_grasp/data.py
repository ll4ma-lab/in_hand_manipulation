"""Readers for the in-grasp benchmark data in ``in_grasp_manipulation/data``.

Two CSV layouts are used:

``initial_data/goal_poses/<method>.csv`` (no header, 22 columns)
    name, "offset x,y,z", "16 grasp joints", "fingers", initial pose (6),
    desired pose (6), six more pose values (probably an earlier reached pose; unused)

``trajectories/reachable_poses/<method>.csv`` (no header, 23 columns)
    name, trajectory file, "16 grasp joints", "offset x,y,z",
    "python-planner weights", initial pose (6), desired pose (6), reached pose (6)

Rows of the second file correspond one-to-one, in order, with the first.
Each trajectory file ``reachable_poses/<method>/<Obj>_<k>_<row>`` is
space-separated text with one row of 16 joint angles per timestep, produced by
the older offline Python planner (100 steps).
"""

from __future__ import annotations

import csv
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .paths import DATA_ROOT

GOAL_POSES_DIR = DATA_ROOT / "initial_data" / "goal_poses"
REACHABLE_DIR = DATA_ROOT / "trajectories" / "reachable_poses"

# Methods with both a goal-pose CSV and stored trajectories.
REPLAY_METHODS = ("relaxed-rigidity", "relaxed-position", "relaxed-position-orientation", "trinkle")


def _floats(s: str) -> np.ndarray:
    return np.array([float(v) for v in s.split(",")])


@dataclass(frozen=True)
class Goal:
    """One benchmark goal: grasp + initial and desired object poses (palm frame)."""

    row: int
    name: str
    grasp: np.ndarray
    fingers: tuple[int, ...]
    initial_pose: np.ndarray
    desired_pose: np.ndarray
    offset: np.ndarray
    traj_file: str | None = None
    reached_pose: np.ndarray | None = field(default=None, repr=False)

    @property
    def label(self) -> str:
        return f"{self.row:02d} {self.name}" + (f" ({self.traj_file})" if self.traj_file else "")


def load_goal_poses(method: str = "relaxed-rigidity", path: Path | None = None) -> list[Goal]:
    path = Path(path) if path else GOAL_POSES_DIR / f"{method}.csv"
    goals = []
    with open(path, newline="") as f:
        for i, r in enumerate(csv.reader(f)):
            goals.append(
                Goal(
                    row=i,
                    name=r[0],
                    offset=_floats(r[1]),
                    grasp=_floats(r[2]),
                    fingers=tuple(int(v) for v in r[3].split(",")),
                    initial_pose=np.array(r[4:10], dtype=float),
                    desired_pose=np.array(r[10:16], dtype=float),
                )
            )
    return goals


def load_replay_goals(method: str = "relaxed-rigidity") -> list[Goal]:
    """Goals that have a stored trajectory, with fingers taken from the goal-pose CSV."""
    fingers_by_row = [g.fingers for g in load_goal_poses(method)]
    goals = []
    with open(REACHABLE_DIR / f"{method}.csv", newline="") as f:
        for i, r in enumerate(csv.reader(f)):
            goals.append(
                Goal(
                    row=i,
                    name=r[0],
                    traj_file=r[1],
                    grasp=_floats(r[2]),
                    offset=_floats(r[3]),
                    fingers=fingers_by_row[i],
                    initial_pose=np.array(r[5:11], dtype=float),
                    desired_pose=np.array(r[11:17], dtype=float),
                    reached_pose=np.array(r[17:23], dtype=float),
                )
            )
    return goals


def load_joint_trajectory(method: str, traj_file: str) -> np.ndarray:
    """(N, 16) joint trajectory. Its first row is normally the goal's grasp
    (5 relaxed-position Fork files start 0.1 rad off; treat row 0 as the start)."""
    return np.loadtxt(REACHABLE_DIR / method / traj_file, ndmin=2)
