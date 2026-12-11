"""The hand models the planner, kinematics and viewers can run on.

:data:`ALLEGRO_V5` is the pipeline's one hand model: the lab's Allegro V5 right hand (Type B), the hand on
the Med 14 in ``builder`` and play2perfect. Lightning Grasp (``grasps/lg_worker.py``), the C++ planner,
:class:`~in_grasp.kinematics.HandModel` and the viser scene all read the same URDF,
``assets/allegro_v5/allegro_v5_right_b.urdf`` (made by ``in_grasp_py/scripts/make_allegro_v5.py``).
It is the default everywhere.

:data:`ALLEGRO_V4_BALA` is Bala's Allegro V4 (``in_grasp_manipulation/urdf/allegro.urdf``, with his
hand-edited thumb mount). It is kept only to reproduce his benchmark: its stored grasps, goals and results
are V4 data. The benchmark demo, ``bench``, the gait code and their tests ask for it by name.

Both hands are 16 joints in planner order (index, middle, ring, thumb; joints 0..3 each, the thumb last),
which Bala's methods assume (``q.segment(4 * f, 4)``, the thumb as finger 3). The contact frames are the
fingertip sphere centres: his method treats the tip frame as the contact point.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from .paths import ALLEGRO_V5_URDF, PLANNER_URDF

FINGERS = ("index", "middle", "ring", "thumb")


@dataclass(frozen=True)
class HandSpec:
    name: str
    urdf: Path
    joint_names: tuple[str, ...]  # 16, planner order
    contact_frames: tuple[str, ...]  # 4 fingertip sphere centres, planner order (the planner's ee frames)
    tip_links: tuple[str, ...]  # 4 links carrying the fingertip geometry (Lightning Grasp's contact links)
    collision_links: tuple[str, ...]  # 16, 4 per finger: the C++ Config.link_names (unused by the methods)
    tip_radius: float  # fingertip sphere radius, m
    palm_frame: str = "palm_link"
    fingers: tuple[str, ...] = FINGERS

    def __post_init__(self) -> None:
        assert len(self.joint_names) == 16 and len(self.contact_frames) == 4 and len(self.tip_links) == 4


ALLEGRO_V5 = HandSpec(
    name="allegro_v5_right_b",
    urdf=ALLEGRO_V5_URDF,
    joint_names=tuple(f"joint_{i}_0" for i in range(16)),
    contact_frames=tuple(f"link_{4 * f + 3}_0_contact" for f in range(4)),
    tip_links=tuple(f"link_{4 * f + 3}_0_tip" for f in range(4)),
    collision_links=tuple(
        name for f in range(4) for name in (*(f"link_{4 * f + j}_0" for j in range(3)), f"link_{4 * f + 3}_0_contact")
    ),
    tip_radius=0.014,
)

ALLEGRO_V4_BALA = HandSpec(
    name="allegro_v4_bala",
    urdf=PLANNER_URDF,
    joint_names=tuple(f"{f}_joint_{j}" for f in FINGERS for j in range(4)),
    contact_frames=tuple(f"{f}_tip" for f in FINGERS),
    tip_links=tuple(f"{f}_tip" for f in FINGERS),
    collision_links=tuple(f"{f}_{link}" for f in FINGERS for link in ("link_0", "link_1", "link_2", "tip")),
    tip_radius=0.012,
)

HANDS = {h.name: h for h in (ALLEGRO_V5, ALLEGRO_V4_BALA)}
DEFAULT_HAND = ALLEGRO_V5
