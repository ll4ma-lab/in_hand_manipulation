"""Load a hand URDF (:mod:`in_grasp.hand`) with its meshes resolved."""

from __future__ import annotations

import io
import re
from pathlib import Path

import yourdfpy

from .paths import ASSET_ROOT

_PACKAGE_PREFIX = "package://ll4ma_robots_description/"


def _resolve_mesh(fname: str) -> str:
    if fname.startswith(_PACKAGE_PREFIX):
        return str(ASSET_ROOT / "ll4ma_robots_description" / fname[len(_PACKAGE_PREFIX):])
    return fname


def load_hand_urdf(urdf_path: Path | None = None, *, load_meshes: bool = True) -> yourdfpy.URDF:
    """Parse a hand URDF (default: :data:`in_grasp.hand.DEFAULT_HAND`'s) with meshes resolved.

    Relative mesh paths are relative to the URDF's directory; Bala's V4 URDF's
    ``package://ll4ma_robots_description/`` meshes resolve to the vendored copies. That file
    ends with a ``<klampt>`` block (nested ``<link>`` tags for Klampt) that is not URDF; it is
    stripped before parsing.
    """
    if urdf_path is None:
        from .hand import DEFAULT_HAND

        urdf_path = DEFAULT_HAND.urdf
    urdf_dir = Path(urdf_path).resolve().parent

    def resolve(fname: str) -> str:
        fname = _resolve_mesh(fname)
        return fname if "://" in fname or Path(fname).is_absolute() else str(urdf_dir / fname)

    text = re.sub(r"<klampt.*?</klampt>", "", Path(urdf_path).read_text(), flags=re.S)
    return yourdfpy.URDF.load(
        io.BytesIO(text.encode()),
        load_meshes=load_meshes,
        build_scene_graph=True,
        load_collision_meshes=False,
        build_collision_scene_graph=False,
        filename_handler=resolve,
    )
