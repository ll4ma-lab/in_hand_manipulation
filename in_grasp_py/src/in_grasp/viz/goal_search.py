"""Goal-pose search over a grasp library, the first step toward finger gaiting (Allegro V5).

The hand is fixed in ``palm_link`` and every Lightning Grasp grasp carries its own object pose, so an object's
grasps are also a library of poses the hand can hold it in. This demo builds that library from four grasp sets
(:mod:`in_grasp.grasp_library`):

    3 fingertips · 3 fingertips, palm allowed · 4 fingertips · 4 fingertips, palm allowed

keeping every grasp that passes Lightning Grasp's filter (``Library size``, instead of the grasp demo's best
200). Each grasp is labelled 3f, 3f+palm, 4f or 4f+palm by whether the palm actually touches the object.

Drag the gizmo (or type a pose) to set a goal pose for the object. The demo lists every library grasp whose
object pose is within k standard deviations of the goal, d = sqrt((Δpos/σ_pos)² + (Δrot/σ_rot)²) ≤ k: the
candidate goal states. Step through them to see the hand holding the object there.

    uv run in-grasp-demo --goal-search [--object Apple] [--grasp-config FILE]

Grasp sets come from the same cache and Lightning Grasp worker as the grasp demo (:mod:`in_grasp.grasps`).
"""

from __future__ import annotations

import random
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import trimesh
import viser
from scipy.spatial.transform import Rotation

from ..config import GraspSettings
from ..grasp_library import DEFAULT_LIBRARY_SIZE, PALM_BATCH_INNER, ROT_MODES, GraspLibrary, load_library
from ..grasps import GraspSet, LightningGrasp
from ..hand import ALLEGRO_V5
from ..kinematics import HandModel, wxyz_position_to_matrix
from ..objects import ObjectEntry, catalog
from ..paths import YCB_HINT, ycb_root
from .common import AMBER, GREEN, GREY, RED, HandScene, set_pose
from .planning import LatestWins

CONTACT_COLOR = (230, 40, 160)
NORMAL_LENGTH = 0.015
GHOST_COLOR = (120, 120, 255)
CATEGORY_COLORS = {"3f": (230, 57, 70), "3f+palm": (244, 162, 97), "4f": (69, 123, 157), "4f+palm": (131, 56, 236)}
CATEGORIES = tuple(CATEGORY_COLORS)
SORTS = {"distance to goal": "d", "ε (Ferrari–Canny)": "epsilon", "joint margin of the contact fingers": "contact_margin"}
MAX_DROPDOWN = 200
TABLE_ROWS = 25


def run_goal_search(
    host: str = "0.0.0.0",
    port: int = 8090,
    object_name: str | None = None,
    client: LightningGrasp | None = None,
    block: bool = True,
    grasp_settings: GraspSettings | None = None,
    library_size: int = DEFAULT_LIBRARY_SIZE,
) -> SimpleNamespace | None:
    """Start the goal-search demo. ``client`` defaults to a :class:`LightningGrasp` with ``grasp_settings``
    (default ``grasps.yaml``); the tests pass a stub. With ``block=False`` return the server, GUI handles and
    state instead of serving forever."""
    hand = HandModel(ALLEGRO_V5)
    hand_lock = threading.Lock()  # HandModel.tip_transforms updates the URDF's state
    client = client if client is not None else LightningGrasp(settings=grasp_settings)
    synthesis = getattr(getattr(client, "settings", None), "synthesis", None) or GraspSettings.load().synthesis
    objects: dict[str, ObjectEntry] = {e.name: e for e in catalog()}

    server = viser.ViserServer(host=host, port=port, verbose=False)
    control = server.scene.add_transform_controls("/goal_control", scale=0.07, line_width=2.0)
    scene = HandScene(server, hand, goal_parent="/goal_control")

    state: dict = {"entry": None, "library": None, "result": None, "cands": np.zeros(0, dtype=int),
                   "labels": [], "syncing": False, "ghosts": [], "contacts": [], "busy": False}

    # ---------------- GUI ----------------
    with server.gui.add_folder("Object"):
        gui_object = server.gui.add_dropdown("Object", list(objects) or ["(no YCB meshes)"])
        gui_path = server.gui.add_text("Mesh file", "", hint="A mesh in metres (anything trimesh loads)")
        gui_load = server.gui.add_button("Load mesh file")
        gui_size = server.gui.add_number(
            "Library size", library_size, min=1, step=100,
            hint="Grasps kept per grasp set (Lightning Grasp's filter.keep); the grasp demo keeps 200",
        )
        gui_palm_batch = server.gui.add_number(
            "Palm sets: inner batch", min(PALM_BATCH_INNER, synthesis.batch_inner), min=1, step=8,
            hint="Lightning Grasp's batch_inner for the palm-allowed sets (the others use grasps.yaml's); "
                 "128 runs out of GPU memory on the V5",
        )
        gui_build = server.gui.add_button("Build library", hint="Load the four grasp sets, generating missing ones")
        gui_regen = server.gui.add_button("Regenerate library", hint="Draw all four grasp sets again (new seed)")
        gui_lib_status = server.gui.add_markdown("")
    with server.gui.add_folder("Goal pose (palm_link)"):
        gui_goal_pos = server.gui.add_vector3("Position (mm)", (90.0, 0.0, 0.0), step=1.0)
        gui_goal_rpy = server.gui.add_vector3("Roll, pitch, yaw (°)", (0.0, 0.0, 0.0), step=5.0)
        gui_goal_btns = server.gui.add_button_group("Set goal to", ["Candidate", "Random grasp", "Mean pose"])
    with server.gui.add_folder("Search"):
        gui_sigma_pos = server.gui.add_number("σ position (mm)", 5.0, min=0.1, step=0.5)
        gui_sigma_rot = server.gui.add_number("σ rotation (°)", 15.0, min=0.1, step=1.0)
        gui_k = server.gui.add_slider("Within k σ", min=0.5, max=5.0, step=0.1, initial_value=2.0)
        gui_rot_mode = server.gui.add_dropdown(
            "Rotation error", list(ROT_MODES), initial_value=ROT_MODES[0],
            hint="Tilt of the object's z axis: ignores spins about z, for objects symmetric about it (the apple)",
        )
        gui_sort = server.gui.add_dropdown("Sort by", list(SORTS))
        with server.gui.add_folder("Grasp types"):
            gui_cats = {c: server.gui.add_checkbox(c, True) for c in CATEGORIES}
    with server.gui.add_folder("Candidates"):
        gui_search_status = server.gui.add_markdown("")
        gui_cand = server.gui.add_dropdown("Candidate", ["(none)"], disabled=True)
        gui_rank = server.gui.add_slider("Rank", min=0, max=1, step=1, initial_value=0, disabled=True)
        gui_nav = server.gui.add_button_group("Step", ["◀ Prev", "Next ▶"])
        gui_info = server.gui.add_markdown("")
        gui_report = server.gui.add_button("Print candidates to the terminal")
        with server.gui.add_folder("Table", expand_by_default=False):
            gui_table = server.gui.add_markdown("")
    with server.gui.add_folder("Library display"):
        gui_cloud = server.gui.add_checkbox("Object centres (all grasps)", True,
                                            hint="Faint: every grasp; bold: the candidates; coloured by grasp type")
        gui_n_ghosts = server.gui.add_slider("Candidate ghosts", min=0, max=20, step=1, initial_value=0)
        gui_contacts = server.gui.add_checkbox("Show contacts", True)
        server.gui.add_markdown(" · ".join(
            f"<span style='color:rgb{c}'>●</span> {name}" for name, c in CATEGORY_COLORS.items()))
    scene.add_display_folder()
    scene.add_status()

    def set_lib_status(text: str, color: str = GREY) -> None:
        gui_lib_status.content = f"<span style='color:{color}'>{text}</span>"

    def goal() -> np.ndarray:
        return wxyz_position_to_matrix(control.wxyz, control.position)

    # ---------------- library ----------------
    def build(entry: ObjectEntry, force: bool) -> None:
        """Load (or generate) the four grasp sets in the background, then search."""
        if state["busy"]:
            return
        state["busy"] = True
        gui_build.disabled = gui_regen.disabled = True

        def work() -> None:
            t0 = time.perf_counter()
            try:
                lib, errors = load_library(client, entry.grasp_mesh, int(gui_size.value), int(gui_palm_batch.value),
                                           force=force, progress=lambda text: set_lib_status(text, AMBER))
                if state["entry"] is not entry:
                    return
                state["library"] = lib
                show_library_status(lib, time.perf_counter() - t0, errors)
                if len(lib):
                    set_goal(lib.object_pose[int(np.argmax(lib.epsilon))])
            except Exception as e:  # keep the UI alive
                if state["entry"] is entry:
                    set_lib_status(f"Building the library failed: {e}", RED)
            finally:
                state["busy"] = False
                gui_build.disabled = gui_regen.disabled = False

        threading.Thread(target=work, daemon=True).start()

    def show_library_status(lib: GraspLibrary, seconds: float, errors: list[str]) -> None:
        rows = ["| grasp set | grasps | palm touches | object poses |", "|---|---|---|---|"]
        for name, gs in lib.sets.items():
            n_poses = len(np.unique(np.round(gs.object_pose[:, :3].reshape(len(gs), -1), 6), axis=0))
            rows.append(f"| {name} | {len(gs)} | {gs.palm_contact.mean():.0%} | {n_poses} |")
        types = " · ".join(f"{c}: {(lib.category == c).sum()}" for c in CATEGORIES)
        text = (f"**{len(lib)} grasps at {lib.n_poses} distinct object poses** ({seconds:.1f} s)\n\n"
                + "\n".join(rows) + f"\n\nBy type: {types}")
        if errors:
            text += "\n\n" + "\n\n".join(f"<span style='color:{RED}'>{e}</span>" for e in errors)
        gui_lib_status.content = text

    def select_object(entry: ObjectEntry) -> None:
        state.update(entry=entry, library=None, result=None, cands=np.zeros(0, dtype=int))
        scene.set_object(f"{entry.name}:{entry.display_mesh}", np.eye(4),
                         mesh=lambda: trimesh.load(entry.display_mesh, force="mesh"))
        clear_contacts()
        for name in ("/library/all", "/library/candidates"):
            server.scene.remove_by_name(name)
        for h in state["ghosts"]:
            h.remove()
        state["ghosts"] = []
        gui_search_status.content = gui_info.content = gui_table.content = ""
        set_lib_status("Loading the grasp sets …", AMBER)
        build(entry, force=False)

    # ---------------- goal ----------------
    def sync_goal_fields() -> None:
        rpy = Rotation.from_quat(np.asarray(control.wxyz, dtype=float), scalar_first=True).as_euler("xyz", degrees=True)
        state["syncing"] = True
        try:
            gui_goal_pos.value = tuple(float(x) for x in np.round(np.asarray(control.position) * 1e3, 2))
            gui_goal_rpy.value = tuple(float(x) for x in np.round(rpy, 2))
        finally:
            state["syncing"] = False

    def set_goal(T: np.ndarray) -> None:
        set_pose(control, T)
        sync_goal_fields()
        request_search()

    @control.on_update
    def _(_) -> None:
        if state["syncing"]:
            return
        sync_goal_fields()
        request_search()

    def on_goal_fields(_) -> None:
        if state["syncing"]:
            return
        T = np.eye(4)
        T[:3, :3] = Rotation.from_euler("xyz", gui_goal_rpy.value, degrees=True).as_matrix()
        T[:3, 3] = np.asarray(gui_goal_pos.value, dtype=float) * 1e-3
        set_pose(control, T)
        request_search()

    gui_goal_pos.on_update(on_goal_fields)
    gui_goal_rpy.on_update(on_goal_fields)

    @gui_goal_btns.on_click
    def _(_) -> None:
        lib = state["library"]
        if lib is None or not len(lib):
            return
        if gui_goal_btns.value == "Candidate":
            i = selected()
            if i is not None:
                set_goal(lib.object_pose[i])
        elif gui_goal_btns.value == "Random grasp":
            set_goal(lib.object_pose[random.randrange(len(lib))])
        else:
            set_goal(lib.mean_pose())

    # ---------------- search ----------------
    def run_search(_=None) -> None:
        lib: GraspLibrary | None = state["library"]
        if lib is None or not len(lib):
            return
        prev = selected()
        k = float(gui_k.value)
        res = lib.search(goal(), float(gui_sigma_pos.value) * 1e-3, np.radians(float(gui_sigma_rot.value)), k,
                         gui_rot_mode.value, {c for c, h in gui_cats.items() if h.value})
        cands = res.candidates
        key = SORTS[gui_sort.value]
        if key != "d":
            cands = cands[np.argsort(-getattr(lib, key)[cands], kind="stable")]
        state.update(result=res, cands=cands)

        n = len(cands)
        if n:
            types = " · ".join(f"{c}: {(lib.category[cands] == c).sum()}" for c in CATEGORIES)
            gui_search_status.content = (f"**{n} candidate grasps at {len(np.unique(lib.pose_group[cands]))} "
                                         f"distinct object poses** within {k:.1f} σ  \n{types}")
        elif res.nearest is not None:
            j = res.nearest
            gui_search_status.content = (
                f"<span style='color:{AMBER}'>**No grasp within {k:.1f} σ.**</span> Nearest (shown): #{j} "
                f"({lib.category[j]}) at {res.d[j]:.2f} σ: {res.dpos[j] * 1e3:.1f} mm, "
                f"{np.degrees(res.drot[j]):.1f}° from the goal")
        else:
            gui_search_status.content = "No grasp types selected."

        state["labels"] = [label(r, i) for r, i in enumerate(cands[:MAX_DROPDOWN])]
        state["syncing"] = True
        try:
            gui_cand.options = state["labels"] or ["(none)"]
            gui_cand.disabled = n == 0
            gui_rank.max = max(1, n - 1)
            gui_rank.disabled = n < 2
        finally:
            state["syncing"] = False
        show_table()
        show_library()
        r = int(np.flatnonzero(cands == prev)[0]) if prev is not None and prev in cands else 0
        select_rank(r)

    searcher = LatestWins(run_search)

    def request_search() -> None:
        searcher.submit(True)

    for h in (gui_sigma_pos, gui_sigma_rot, gui_k, gui_rot_mode, gui_sort, *gui_cats.values()):
        h.on_update(lambda _: request_search())

    def label(r: int, i: int) -> str:
        lib, res = state["library"], state["result"]
        return (f"{r + 1}. #{i} {lib.category[i]} · {res.d[i]:.2f} σ · {res.dpos[i] * 1e3:.1f} mm · "
                f"{np.degrees(res.drot[i]):.1f}°")

    def show_table() -> None:
        lib, res, cands = state["library"], state["result"], state["cands"]
        if not len(cands):
            gui_table.content = ""
            return
        rows = ["| rank | grasp | pose | type | Δpos mm | Δrot ° | d (σ) | ε |", "|---|---|---|---|---|---|---|---|"]
        for r, i in enumerate(cands[:TABLE_ROWS]):
            rows.append(f"| {r + 1} | {i} | {lib.pose_group[i]} | {lib.category[i]} | {res.dpos[i] * 1e3:.1f} | "
                        f"{np.degrees(res.drot[i]):.1f} | {res.d[i]:.2f} | {lib.epsilon[i]:.3f} |")
        if len(cands) > TABLE_ROWS:
            rows.append(f"\n… and {len(cands) - TABLE_ROWS} more (Print candidates to the terminal)")
        gui_table.content = "\n".join(rows)

    def report() -> str:
        lib, res, cands = state["library"], state["result"], state["cands"]
        if lib is None or res is None:
            return ""
        G = goal()
        rpy = Rotation.from_matrix(G[:3, :3]).as_euler("xyz", degrees=True)
        lines = [
            f"Candidate goal states for {state['entry'].name}",
            f"goal: position {np.round(G[:3, 3] * 1e3, 1)} mm, roll/pitch/yaw {np.round(rpy, 1)}°",
            f"σ position {gui_sigma_pos.value} mm, σ rotation {gui_sigma_rot.value}°, within {gui_k.value} σ, "
            f"rotation error: {gui_rot_mode.value}",
            f"{len(cands)} candidate grasps at {len(np.unique(lib.pose_group[cands]))} distinct object poses",
            f"{'rank':>4} {'grasp':>6} {'pose':>5} {'type':<8} {'dpos_mm':>8} {'drot_deg':>8} {'d_sigma':>7} "
            f"{'epsilon':>7}  fingers",
        ]
        for r, i in enumerate(cands):
            gs, j = lib.locate(i)
            lines.append(f"{r + 1:>4} {i:>6} {lib.pose_group[i]:>5} {lib.category[i]:<8} {res.dpos[i] * 1e3:>8.2f} "
                         f"{np.degrees(res.drot[i]):>8.2f} {res.d[i]:>7.2f} {lib.epsilon[i]:>7.3f}  "
                         f"{'+'.join(gs.finger_names(j))}")
        return "\n".join(lines)

    @gui_report.on_click
    def _(_) -> None:
        print(report(), flush=True)

    # ---------------- selection ----------------
    def selected() -> int | None:
        res, cands = state["result"], state["cands"]
        if res is None:
            return None
        if len(cands):
            return int(cands[int(np.clip(int(gui_rank.value), 0, len(cands) - 1))])
        return res.nearest

    def select_rank(r: int) -> None:
        cands = state["cands"]
        if len(cands):
            r = int(np.clip(r, 0, len(cands) - 1))
            state["syncing"] = True
            try:
                gui_rank.value = r
                if r < len(state["labels"]):
                    gui_cand.value = state["labels"][r]
            finally:
                state["syncing"] = False
        show_selected()

    @gui_cand.on_update
    def _(_) -> None:
        if not state["syncing"] and gui_cand.value in state["labels"]:
            select_rank(state["labels"].index(gui_cand.value))

    @gui_rank.on_update
    def _(_) -> None:
        if not state["syncing"]:
            select_rank(int(gui_rank.value))

    @gui_nav.on_click
    def _(_) -> None:
        if len(state["cands"]):
            select_rank(int(gui_rank.value) + (-1 if gui_nav.value.startswith("◀") else 1))

    def clear_contacts() -> None:
        for h in state["contacts"]:
            h.remove()
        state["contacts"] = []

    def draw_contacts(gs: GraspSet, j: int) -> None:
        """Contact points and inward normals in the object frame, as the grasp demo draws them."""
        clear_contacts()
        T_inv = np.linalg.inv(gs.object_pose[j])
        pos = (T_inv[:3, :3] @ gs.contact_pos[j].T).T + T_inv[:3, 3]
        nrm = (T_inv[:3, :3] @ gs.contact_normal[j].T).T
        for k, p in enumerate(pos):
            state["contacts"].append(server.scene.add_icosphere(
                f"/object/contacts/{k}", radius=0.0025, color=CONTACT_COLOR, position=p, visible=gui_contacts.value))
        state["contacts"].append(server.scene.add_line_segments(
            "/object/contacts/normals", points=np.stack([pos - nrm * NORMAL_LENGTH, pos], axis=1).astype(np.float32),
            colors=CONTACT_COLOR, thickness=0.0006, visible=gui_contacts.value))

    def show_selected() -> None:
        lib, res, i = state["library"], state["result"], selected()
        if lib is None or i is None:
            return
        gs, j = lib.locate(i)
        fingers = [f for f in range(4) if gs.fingers[j, f]]
        scene.set_fingers(fingers)
        with hand_lock:
            tips = hand.tip_transforms(gs.q[j])[:, :3, 3]
        scene.show(gs.q[j], gs.object_pose[j], tips)
        draw_contacts(gs, j)
        in_set = len(state["cands"]) and i in state["cands"]
        head = (f"**Candidate {int(gui_rank.value) + 1} of {len(state['cands'])}**" if in_set
                else "**Nearest grasp** (outside the threshold)")
        shared = int((lib.pose_group == lib.pose_group[i]).sum())
        palm = " + palm" if gs.palm_contact[j] else ""
        gui_info.content = (
            f"{head}: grasp #{i}, **{lib.category[i]}** ({'+'.join(gs.finger_names(j))}{palm})  \n"
            f"{res.dpos[i] * 1e3:.1f} mm, {np.degrees(res.drot[i]):.1f}° from the goal ({res.d[i]:.2f} σ)  \n"
            f"ε {gs.metrics['epsilon'][j]:.3f} · contact-finger joint margin {gs.metrics['contact_margin'][j]:.0%}  \n"
            f"Object pose {lib.pose_group[i]}, shared by {shared} grasp{'s' if shared != 1 else ''} "
            f"· from the set '{lib.names[lib.set_idx[i]]}' (#{j})"
        )
        scene.set_status(f"Showing grasp #{i} ({lib.category[i]})", GREEN if in_set else AMBER)

    def show_library() -> None:
        lib, cands = state["library"], state["cands"]
        if lib is None or not len(lib):
            return
        cols = np.array([CATEGORY_COLORS[c] for c in lib.category], dtype=float)
        if gui_cloud.value:
            faint = (0.35 * cols + 0.65 * 235).astype(np.uint8)
            server.scene.add_point_cloud("/library/all", lib.com.astype(np.float32), faint, point_size=0.0015,
                                         point_shape="circle")
            if len(cands):
                server.scene.add_point_cloud("/library/candidates", lib.com[cands].astype(np.float32),
                                             cols[cands].astype(np.uint8), point_size=0.004, point_shape="circle")
            else:
                server.scene.remove_by_name("/library/candidates")
        else:
            server.scene.remove_by_name("/library/all")
            server.scene.remove_by_name("/library/candidates")
        # Ghost meshes at the top candidates' poses: created once per object, then only moved.
        n = min(int(gui_n_ghosts.value), len(cands))
        if n > len(state["ghosts"]):
            mesh = trimesh.load(state["entry"].grasp_mesh, force="mesh")
            v, f = np.asarray(mesh.vertices, dtype=np.float32), np.asarray(mesh.faces, dtype=np.uint32)
            while len(state["ghosts"]) < n:
                state["ghosts"].append(server.scene.add_mesh_simple(
                    f"/library/ghosts/{len(state['ghosts'])}", v, f, color=GHOST_COLOR, opacity=0.15))
        for g, h in enumerate(state["ghosts"]):
            h.visible = g < n
            if g < n:
                set_pose(h, lib.object_pose[cands[g]])

    for h in (gui_cloud, gui_n_ghosts):
        h.on_update(lambda _: show_library())

    @gui_contacts.on_update
    def _(_) -> None:
        for h in state["contacts"]:
            h.visible = gui_contacts.value

    # ---------------- object ----------------
    @gui_object.on_update
    def _(_) -> None:
        entry = objects.get(gui_object.value)
        if entry is not None and entry is not state["entry"]:
            select_object(entry)

    def load_mesh_file(path: str) -> bool:
        try:
            entry = ObjectEntry.from_path(path.strip())
        except Exception as e:
            set_lib_status(f"Can't load that mesh: {e}", RED)
            return False
        name = f"file: {entry.name}"
        objects[name] = ObjectEntry(name, entry.display_mesh, entry.grasp_mesh, entry.max_extent)
        gui_object.options = list(objects)
        if gui_object.value != name:
            gui_object.value = name  # its callback selects
        else:
            select_object(objects[name])
        return True

    @gui_load.on_click
    def _(_) -> None:
        load_mesh_file(gui_path.value)

    @gui_build.on_click
    def _(_) -> None:
        if state["entry"] is not None:
            build(state["entry"], force=False)

    @gui_regen.on_click
    def _(_) -> None:
        if state["entry"] is not None:
            build(state["entry"], force=True)

    if object_name and Path(object_name).expanduser().is_file():
        gui_path.value = object_name
        load_mesh_file(object_name)
    elif objects:
        first = objects.get(object_name) if object_name else None
        if object_name and first is None:
            first = next((e for e in objects.values() if e.ycb_id == object_name), None)
        if object_name and first is None:
            raise ValueError(f"unknown object {object_name!r}: a catalogue name, YCB id or mesh file")
        first = first or next(iter(objects.values()))
        if gui_object.value != first.name:
            gui_object.value = first.name  # its callback selects
        else:
            select_object(first)
    else:
        set_lib_status(f"No YCB meshes in {ycb_root()}: {YCB_HINT}. Or load a mesh file.", AMBER)

    def wait_idle(timeout: float = 60.0) -> bool:
        """Tests: wait for the library build and the search to finish."""
        t0 = time.time()
        time.sleep(0.05)
        while state["busy"] and time.time() - t0 < timeout:
            time.sleep(0.05)
        return searcher.wait_idle(max(0.0, timeout - (time.time() - t0)))

    app = SimpleNamespace(
        server=server, state=state, scene=scene, control=control, client=client, objects=objects,
        set_goal=set_goal, goal=goal, select_rank=select_rank, selected=selected, report=report,
        load_mesh_file=load_mesh_file, build=lambda force=False: build(state["entry"], force), wait_idle=wait_idle,
        gui=SimpleNamespace(
            object=gui_object, path=gui_path, size=gui_size, palm_batch=gui_palm_batch, build=gui_build, regen=gui_regen,
            lib_status=gui_lib_status, goal_pos=gui_goal_pos, goal_rpy=gui_goal_rpy, goal_btns=gui_goal_btns,
            sigma_pos=gui_sigma_pos, sigma_rot=gui_sigma_rot, k=gui_k, rot_mode=gui_rot_mode, sort=gui_sort,
            cats=gui_cats, search_status=gui_search_status, cand=gui_cand, rank=gui_rank, nav=gui_nav,
            info=gui_info, table=gui_table, cloud=gui_cloud, n_ghosts=gui_n_ghosts, contacts=gui_contacts,
        ),
    )
    if not block:
        return app
    print(f"in_grasp goal-search demo (grasp library, Allegro V5) on http://localhost:{server.get_port()}")
    try:
        while True:
            time.sleep(10.0)
    finally:
        client.close()
