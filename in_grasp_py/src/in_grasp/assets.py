"""Load the Allegro hand URDF that the planner uses."""

from __future__ import annotations

import io
import re
from pathlib import Path

import yourdfpy

from .paths import ASSET_ROOT, PLANNER_URDF

_PACKAGE_PREFIX = "package://ll4ma_robots_description/"


def _resolve_mesh(fname: str) -> str:
    if fname.startswith(_PACKAGE_PREFIX):
        return str(ASSET_ROOT / "ll4ma_robots_description" / fname[len(_PACKAGE_PREFIX):])
    return fname


def load_hand_urdf(urdf_path: Path = PLANNER_URDF, *, load_meshes: bool = True) -> yourdfpy.URDF:
    """Parse ``allegro.urdf`` with meshes resolved to the vendored copies.

    The file ends with a ``<klampt>`` block (nested ``<link>`` tags for Klampt)
    that is not URDF; it is stripped before parsing.
    """
    text = re.sub(r"<klampt.*?</klampt>", "", Path(urdf_path).read_text(), flags=re.S)
    return yourdfpy.URDF.load(
        io.BytesIO(text.encode()),
        load_meshes=load_meshes,
        build_scene_graph=True,
        load_collision_meshes=False,
        build_collision_scene_graph=False,
        filename_handler=_resolve_mesh,
    )
