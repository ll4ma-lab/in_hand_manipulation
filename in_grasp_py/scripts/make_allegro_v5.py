#!/usr/bin/env python3
"""Builds the pipeline's one hand model: the lab's Allegro V5 right hand (Type B), hand only.

    uv run python in_grasp_py/scripts/make_allegro_v5.py [--source <allegro_hand_ros2_v5 checkout>]

Writes in_grasp_py/src/in_grasp/assets/allegro_v5/: allegro_v5_right_b.urdf, meshes/*.stl, LICENSE,
NOTICE.md. Lightning Grasp, the planner (KDL), HandModel and the viser scene all read that one URDF.

Source: ll4ma-lab/allegro_hand_ros2_v5 at the commit builder pins for the lab robot (SOURCE_COMMIT).
Without --source the script sparse-clones that commit into ~/.cache/in_grasp/sources.

The macro allegro_hand_right_B_macro.xacro is plain URDF inside a xacro:macro (its only parameter is the
parent of palm_link), so it is read directly and xacro isn't needed. Edits, and nothing else:
- palm_link is the root: the macro's allegro_palm_joint (parent -> palm_link) is dropped.
- <dynamics> is dropped (the controller's damping and friction; no stage here uses them), and so is
  palm_link's <inertial> (KDL warns about an inertial on the root link).
- package://allegro_hand_controllers/meshes/X.stl -> meshes/X.stl (copied byte for byte; in mm, with the
  macro's scale 0.001).
- Four frame-only links link_{3,7,11,15}_0_contact are added on fixed joints under link_*_0_tip, at
  each fingertip's hemisphere centre: the tip collision mesh's x/y bounds centre, one radius below its top,
  with radius = half its x extent (14 mm). That is how play2perfect derives its fingertip offsets
  (scripts/med14_allegro/derive_spec.py:fingertip_offsets). Bala's planner treats the tip frame as the
  sphere centre, so these are its ee frames.
"""
from __future__ import annotations

import argparse
import hashlib
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
from trimesh.transformations import euler_matrix

SOURCE_REPO = "https://github.com/ll4ma-lab/allegro_hand_ros2_v5.git"
SOURCE_BRANCH = "master-4finger"
SOURCE_COMMIT = "131b7c8f17d2ed8b54d85066930c31d5e0887158"
MACRO = "allegro_hand_controllers/urdf/allegro_hand_right_B_macro.xacro"
MESH_URI = "package://allegro_hand_controllers/meshes/"
XACRO_NS = "{http://www.ros.org/wiki/xacro}"

REPO_ROOT = Path(__file__).resolve().parents[2]
OUT = REPO_ROOT / "in_grasp_py/src/in_grasp/assets/allegro_v5"
URDF_NAME = "allegro_v5_right_b.urdf"
TIPS = ("link_3_0_tip", "link_7_0_tip", "link_11_0_tip", "link_15_0_tip")


def fetch(dest: Path) -> Path:
    """Sparse-clones SOURCE_COMMIT (urdf, meshes, LICENSE) into dest, once."""
    if (dest / MACRO).exists():
        return dest
    dest.parent.mkdir(parents=True, exist_ok=True)
    run = lambda *a: subprocess.run(["git", "-C", str(dest), *a], check=True)
    subprocess.run(["git", "clone", "--filter=blob:none", "--no-checkout", "--branch", SOURCE_BRANCH,
                    SOURCE_REPO, str(dest)], check=True)
    run("sparse-checkout", "set", "--no-cone", "/LICENSE", "/allegro_hand_controllers/urdf/",
        "/allegro_hand_controllers/meshes/")
    run("checkout", SOURCE_COMMIT)
    return dest


def source_commit(src: Path) -> str:
    try:
        return subprocess.run(["git", "-C", str(src), "rev-parse", "HEAD"], check=True, capture_output=True,
                              text=True).stdout.strip()
    except (subprocess.CalledProcessError, FileNotFoundError):
        return "unknown"


def origin_matrix(el: ET.Element | None) -> np.ndarray:
    if el is None:
        return np.eye(4)
    rpy = [float(v) for v in el.get("rpy", "0 0 0").split()]
    xyz = [float(v) for v in el.get("xyz", "0 0 0").split()]
    T = euler_matrix(*rpy, "sxyz")
    T[:3, 3] = xyz
    return T


def tip_sphere(link: ET.Element, mesh_dir: Path) -> tuple[np.ndarray, float]:
    """(centre in the tip link's frame, radius) of the fingertip hemisphere, from its collision mesh."""
    col = link.find("collision")
    mesh_el = col.find("geometry/mesh")
    mesh = trimesh.load(mesh_dir / Path(mesh_el.get("filename")).name, force="mesh")
    mesh.apply_scale([float(s) for s in mesh_el.get("scale", "1 1 1").split()])
    mesh.apply_transform(origin_matrix(col.find("origin")))
    lo, hi = mesh.bounds
    radius = (hi[0] - lo[0]) / 2
    return np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2] - radius]), float(radius)


def fmt(v) -> str:
    return " ".join(f"{x:.6g}" if abs(x) > 1e-12 else "0" for x in v)


def build(src: Path, out: Path) -> dict:
    tree = ET.parse(src / MACRO)
    macro = tree.getroot().find(f"{XACRO_NS}macro")
    mesh_src = src / "allegro_hand_controllers/meshes"

    robot = ET.Element("robot", name="allegro_v5_right_b")
    meshes: set[str] = set()
    for el in macro:
        if el.tag == "joint" and el.get("name") == "allegro_palm_joint":
            continue
        if el.tag not in ("link", "joint"):
            raise SystemExit(f"unexpected element in the macro: {el.tag}")
        for dyn in el.findall("dynamics"):
            el.remove(dyn)
        if el.tag == "link" and el.get("name") == "palm_link":
            for inertial in el.findall("inertial"):
                el.remove(inertial)
        for m in el.iter("mesh"):
            fn = m.get("filename")
            assert fn.startswith(MESH_URI), fn
            meshes.add(fn[len(MESH_URI):])
            m.set("filename", "meshes/" + fn[len(MESH_URI):])
        robot.append(el)

    out.mkdir(parents=True, exist_ok=True)
    (out / "meshes").mkdir(exist_ok=True)
    for name in sorted(meshes):
        shutil.copyfile(mesh_src / name, out / "meshes" / name)

    links = {l.get("name"): l for l in robot.findall("link")}
    contacts = {}
    for tip in TIPS:
        centre, radius = tip_sphere(links[tip], out / "meshes")
        name = tip.replace("_tip", "_contact")
        contacts[name] = (centre, radius)
        robot.append(ET.Comment(f" fingertip hemisphere centre (radius {radius * 1000:.1f} mm), added by "
                                "in_grasp_py/scripts/make_allegro_v5.py "))
        ET.SubElement(robot, "link", name=name)
        j = ET.SubElement(robot, "joint", name=name.replace("link_", "joint_"), type="fixed")
        ET.SubElement(j, "parent", link=tip)
        ET.SubElement(j, "child", link=name)
        ET.SubElement(j, "origin", rpy="0 0 0", xyz=fmt(centre))

    commit = source_commit(src)
    header = (f" Allegro V5 right hand (Type B), hand only, root palm_link. Generated by "
              f"in_grasp_py/scripts/make_allegro_v5.py from {SOURCE_REPO} @ {commit} ({MACRO}); "
              "see NOTICE.md. Do not edit by hand. ")
    ET.indent(robot, "  ")
    text = ('<?xml version="1.0"?>\n<!--' + header + "-->\n" + ET.tostring(robot, encoding="unicode") + "\n")
    (out / URDF_NAME).write_text(text)
    shutil.copyfile(src / "LICENSE", out / "LICENSE")
    (out / "NOTICE.md").write_text(NOTICE.format(repo=SOURCE_REPO, commit=commit, macro=MACRO,
                                                 meshes=", ".join(sorted(meshes)),
                                                 contacts="\n".join(
                                                     f"| `{n}` | {fmt(c)} | {r * 1000:.1f} |"
                                                     for n, (c, r) in contacts.items())))
    return {"urdf": out / URDF_NAME, "sha256": hashlib.sha256(text.encode()).hexdigest(), "contacts": contacts}


NOTICE = """# Allegro V5 right hand (Type B): provenance

`allegro_v5_right_b.urdf` and `meshes/` are generated by `in_grasp_py/scripts/make_allegro_v5.py` from
{repo} @ `{commit}` (`{macro}`). That is the commit `builder` pins for the lab's Med 14 + Allegro V5 robot
(`lego_death_star_project/builder/assets/robots/lab/SOURCES.md`), so the joints here are the lab robot's.
The source is BSD 2-Clause licensed (Copyright (c) 2024 WonikRobotics_official); see `LICENSE`.

Changes from the source macro:
- `palm_link` is the root: the macro's `allegro_palm_joint` (mount -> `palm_link`) is dropped.
- `<dynamics>` is dropped, and so is `palm_link`'s `<inertial>` (KDL warns about an inertial on the root).
- Mesh URIs `package://allegro_hand_controllers/meshes/X.stl` become `meshes/X.stl`. The meshes ({meshes})
  are copied unchanged; they are in millimetres, scaled by 0.001 in the URDF.
- Four frame-only links are added on fixed joints under the tip links, at each fingertip hemisphere centre
  (centre of the tip collision mesh's x/y bounds, one radius below its top, radius = half its x extent):

| Link | Origin in its `link_*_0_tip` parent (m) | Radius (mm) |
|---|---|---|
{contacts}
"""


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", type=Path, help="an allegro_hand_ros2_v5 checkout (default: fetch the pinned "
                                                "commit into ~/.cache/in_grasp/sources)")
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args()
    src = a.source or fetch(Path.home() / ".cache/in_grasp/sources/allegro_hand_ros2_v5")
    commit = source_commit(src)
    if commit not in ("unknown", SOURCE_COMMIT):
        raise SystemExit(f"{src} is at {commit}, expected {SOURCE_COMMIT}")
    r = build(src, a.out)
    print(f"wrote {r['urdf']} (sha256 {r['sha256'][:12]})")
    for n, (c, rad) in r["contacts"].items():
        print(f"  {n}: {fmt(c)} in its tip frame, r {rad * 1000:.1f} mm")


if __name__ == "__main__":
    main()
