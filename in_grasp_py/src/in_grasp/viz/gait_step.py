"""Finger gaiting, step 1: a relaxed-rigidity move to a reachable pose with different contacts, then the switch.

1. Pick a start grasp (a fingertip grasp from the object's library) and drag the gizmo to the final goal.
2. "Find next step" expands the gait graph (:mod:`in_grasp.gait_graph`) from the start: edges to the library grasps
   near the goal first, then to nearby grasps with a different set of fingertips. An edge is reachable when the
   start carries the object to that grasp's pose with its contacts held (relaxed rigidity) and the hand can then
   switch to that grasp's contacts: the new finger onto its contact, the old finger off, clear of the object and in
   force closure. Reachable edges are ranked by how close they leave the object to the goal.
3. The best few are planned with Bala's planner (SNOPT when built); "Plan with Bala's planner" plans the selected one.
   Play shows the move, then the new finger placed and the old finger lifted.
4. "Make this the start" continues from where the edge leaves the hand: step 2 is the same again.

    uv run in-grasp-demo --gait-step [--object Apple] [--planner-config FILE] [--grasp-config FILE]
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

from ..config import GraspSettings, PlannerSettings
from ..gait_graph import Edge, Expansion, GaitGraph, GaitParams, describe
from ..grasp_library import DEFAULT_LIBRARY_SIZE, PALM_BATCH_INNER, GraspLibrary, load_library, pose_errors
from ..grasps import LightningGrasp
from ..hand import ALLEGRO_V5, FINGERS
from ..kinematics import HandModel, wxyz_position_to_matrix
from ..objects import ObjectEntry, catalog
from ..paths import YCB_HINT, ycb_root
from .common import AMBER, GREEN, GREY, RED, HandScene, Player, set_pose

STATE_COLORS = {"untested": (200, 200, 200), "unreachable": (220, 60, 60), "reachable": (40, 170, 80),
                "goal": (60, 110, 235)}
TARGET_COLOR = (40, 170, 80)
MAX_DROPDOWN = 100
TABLE_ROWS = 20


def run_gait_step(
    host: str = "0.0.0.0",
    port: int = 8090,
    object_name: str | None = None,
    client: LightningGrasp | None = None,
    block: bool = True,
    settings: PlannerSettings | None = None,
    grasp_settings: GraspSettings | None = None,
    library_size: int = DEFAULT_LIBRARY_SIZE,
) -> SimpleNamespace | None:
    """Start the step-1 gait demo. ``settings``: Bala's planner (default ``planner.yaml``); ``client`` defaults to
    a :class:`LightningGrasp` with ``grasp_settings``; the tests pass a stub. With ``block=False`` return the server,
    GUI handles and state instead of serving forever."""
    settings = settings if settings is not None else PlannerSettings.load()
    hand = HandModel(ALLEGRO_V5)
    hand_lock = threading.Lock()
    client = client if client is not None else LightningGrasp(settings=grasp_settings)
    synthesis = getattr(getattr(client, "settings", None), "synthesis", None) or GraspSettings.load().synthesis
    objects: dict[str, ObjectEntry] = {e.name: e for e in catalog()}

    server = viser.ViserServer(host=host, port=port, verbose=False)
    control = server.scene.add_transform_controls("/goal_control", scale=0.07, line_width=2.0)
    scene = HandScene(server, hand, goal_parent="/goal_control")

    state: dict = {
        "entry": None, "library": None, "graph": None, "source": None, "start_rank": 0, "expansion": None,
        "edges": [], "edge": None, "frames": None, "busy": False, "syncing": False, "target_mesh": None,
        "stop": threading.Event(), "history": [],
    }

    # ---------------- GUI ----------------
    with server.gui.add_folder("Object"):
        gui_object = server.gui.add_dropdown("Object", list(objects) or ["(no YCB meshes)"])
        gui_path = server.gui.add_text("Mesh file", "", hint="A mesh in metres (anything trimesh loads)")
        gui_load = server.gui.add_button("Load mesh file")
        gui_size = server.gui.add_number("Library size", library_size, min=1, step=100,
                                         hint="Grasps kept per grasp set (Lightning Grasp's filter.keep)")
        gui_palm_batch = server.gui.add_number("Palm sets: inner batch", min(PALM_BATCH_INNER, synthesis.batch_inner),
                                               min=1, step=8)
        gui_build = server.gui.add_button("Build library")
        gui_lib_status = server.gui.add_markdown("")
    with server.gui.add_folder("Start grasp"):
        gui_start_rank = server.gui.add_slider("Start (by ε)", min=0, max=1, step=1, initial_value=0, disabled=True,
                                               hint="Fingertip grasps of the library, best ε first")
        gui_start_random = server.gui.add_button("Random start")
        gui_start_info = server.gui.add_markdown("")
    with server.gui.add_folder("Final goal"):
        gui_goal_random = server.gui.add_button("Random library pose")
        gui_goal_info = server.gui.add_markdown("Drag the gizmo to the final goal pose.")
    with server.gui.add_folder("Search"):
        gui_sigma_pos = server.gui.add_number("σ position (mm)", 5.0, min=0.1, step=0.5)
        gui_sigma_rot = server.gui.add_number("σ rotation (°)", 15.0, min=0.1, step=1.0)
        gui_k = server.gui.add_slider("Reached within k σ", min=0.5, max=6.0, step=0.1, initial_value=2.0,
                                      hint="A move reaches a grasp's pose when it ends this close to it")
        gui_max_dpos = server.gui.add_number("Try poses within (mm)", 40.0, min=1.0, step=5.0)
        gui_max_drot = server.gui.add_number("… and within (°)", 60.0, min=1.0, step=5.0)
        gui_budget = server.gui.add_number("Poses to try", 60, min=1, step=10)
        gui_per_pose = server.gui.add_number("Grasps per pose", 10, min=1, step=1)
        gui_clearance = server.gui.add_number("Finger clearance (mm)", 2.0, min=0.0, step=0.5)
        gui_approach = server.gui.add_number("Approach / lift (mm)", 10.0, min=1.0, step=1.0)
        gui_auto_verify = server.gui.add_number("Plan the best (Bala's planner)", 5, min=0, step=1)
        gui_find = server.gui.add_button("Find next step", color="green")
        gui_stop = server.gui.add_button("Stop", disabled=True)
        gui_progress = server.gui.add_markdown("")
    with server.gui.add_folder("Next step"):
        gui_summary = server.gui.add_markdown("")
        gui_edge = server.gui.add_dropdown("Edge", ["(none)"], disabled=True)
        gui_edge_rank = server.gui.add_slider("Rank", min=0, max=1, step=1, initial_value=0, disabled=True)
        gui_edge_info = server.gui.add_markdown("")
        gui_verify = server.gui.add_button("Plan with Bala's planner", disabled=True)
        gui_take = server.gui.add_button("Make this the start", disabled=True,
                                         hint="Continue from where this edge leaves the hand (the next gait step)")
        with server.gui.add_folder("Edges", expand_by_default=False):
            gui_table = server.gui.add_markdown("")
    with server.gui.add_folder("Playback"):
        player = Player(server, lambda i: show_frame(i), lambda: float(gui_duration.value) / max(1, player.n - 1),
                        label="Frame")
        gui_duration = server.gui.add_slider("Duration (s)", min=0.5, max=10.0, step=0.5, initial_value=4.0)
        gui_caption = server.gui.add_markdown("")
    with server.gui.add_folder("Library display"):
        gui_cloud = server.gui.add_checkbox("Object centres by edge state", True)
        server.gui.add_markdown(" · ".join(f"<span style='color:rgb{c}'>●</span> {n}" for n, c in STATE_COLORS.items()))
    scene.add_display_folder()
    scene.add_status()

    def set_lib_status(text: str, color: str = GREY) -> None:
        gui_lib_status.content = f"<span style='color:{color}'>{text}</span>"

    def goal() -> np.ndarray:
        return wxyz_position_to_matrix(control.wxyz, control.position)

    def params() -> GaitParams:
        return GaitParams(
            sigma_pos=float(gui_sigma_pos.value) * 1e-3, sigma_rot=np.radians(float(gui_sigma_rot.value)),
            k_sigma=float(gui_k.value), max_dpos=float(gui_max_dpos.value) * 1e-3,
            max_drot=np.radians(float(gui_max_drot.value)), pose_budget=int(gui_budget.value),
            per_pose=int(gui_per_pose.value), approach=float(gui_approach.value) * 1e-3,
            clearance=float(gui_clearance.value) * 1e-3, mu=float(synthesis.mu),
        )

    def set_busy(busy: bool) -> None:
        state["busy"] = busy
        gui_find.disabled = gui_build.disabled = busy
        gui_stop.disabled = not busy
        gui_verify.disabled = busy or state["edge"] is None
        gui_take.disabled = busy or state["edge"] is None or not state["edge"].reachable

    # ---------------- library ----------------
    def build(entry: ObjectEntry) -> None:
        if state["busy"]:
            return
        set_busy(True)

        def work() -> None:
            try:
                t0 = time.perf_counter()
                lib, errors = load_library(client, entry.grasp_mesh, int(gui_size.value), int(gui_palm_batch.value),
                                           progress=lambda text: set_lib_status(text, AMBER))
                if state["entry"] is not entry:
                    return
                if not len(lib):
                    set_lib_status("No grasps: " + "; ".join(errors), RED)
                    return
                set_lib_status("Preparing the gait graph (signed-distance grid, finger geometry) …", AMBER)
                graph = GaitGraph(lib, entry.grasp_mesh, settings=settings, params=params())
                state.update(library=lib, graph=graph)
                starts = start_order()
                gui_start_rank.max = max(1, len(starts) - 1)
                gui_start_rank.disabled = len(starts) < 2
                types = " · ".join(f"{c}: {(lib.category == c).sum()}" for c in ("3f", "3f+palm", "4f", "4f+palm"))
                text = (f"**{len(lib)} grasps at {lib.n_poses} object poses** ({time.perf_counter() - t0:.1f} s)  \n"
                        f"{types}  \nStarts and switches use the fingertip grasps (3f, 4f).")
                if errors:
                    text += "\n\n" + "\n\n".join(f"<span style='color:{RED}'>{e}</span>" for e in errors)
                gui_lib_status.content = text
                select_start(0)
                tips = start_order()
                if len(tips) > 1:  # a first goal: the fingertip grasp pose farthest from the start
                    T0 = lib.object_pose[tips[0]]
                    far = tips[int(np.argmax(np.linalg.norm(lib.com[tips] - lib.com[tips[0]], axis=1)))]
                    set_pose(control, lib.object_pose[far] if far != tips[0] else T0)
                    show_goal_info()
            except Exception as e:  # keep the UI alive
                set_lib_status(f"Building failed: {type(e).__name__}: {e}", RED)
            finally:
                set_busy(False)

        threading.Thread(target=work, daemon=True).start()

    def start_order() -> np.ndarray:
        lib: GraspLibrary = state["library"]
        tips = np.flatnonzero(np.isin(lib.category, ["3f", "4f"]))
        return tips[np.argsort(-lib.epsilon[tips], kind="stable")]

    def select_object(entry: ObjectEntry) -> None:
        player.stop()
        state.update(entry=entry, library=None, graph=None, source=None, expansion=None, edges=[], edge=None,
                     frames=None, history=[])
        scene.set_object(f"{entry.name}:{entry.display_mesh}", np.eye(4),
                         mesh=lambda: trimesh.load(entry.display_mesh, force="mesh"))
        if state["target_mesh"] is not None:
            state["target_mesh"].remove()
        m = trimesh.load(entry.grasp_mesh, force="mesh")
        state["target_mesh"] = server.scene.add_mesh_simple(
            "/target", np.asarray(m.vertices, dtype=np.float32), np.asarray(m.faces, dtype=np.uint32),
            color=TARGET_COLOR, opacity=0.25, visible=False)
        clear_results()
        set_lib_status("Loading the grasp sets …", AMBER)
        build(entry)

    # ---------------- start and goal ----------------
    def select_start(rank: int) -> None:
        lib = state["library"]
        if lib is None:
            return
        starts = start_order()
        rank = int(np.clip(rank, 0, len(starts) - 1))
        i = int(starts[rank])
        graph: GaitGraph = state["graph"]
        graph.node_state(i)
        state.update(source=i, history=[])
        state["syncing"] = True
        try:
            gui_start_rank.value = rank
        finally:
            state["syncing"] = False
        show_source()

    def show_source() -> None:
        graph: GaitGraph = state["graph"]
        st = graph.states[state["source"]]
        player.stop()
        player.set_length(0)
        clear_results()
        scene.set_fingers(st.fingers)
        with hand_lock:
            tips = hand.tip_transforms(st.q)[:, :3, 3]
        scene.show(st.q, st.object_pose, tips)
        eps, gaps = graph.contacts_eps(st.q, st.object_pose, st.fingers)
        names = "+".join(FINGERS[f] for f in st.fingers)
        steps = f" · after {len(state['history'])} step{'s' if len(state['history']) != 1 else ''}" if state["history"] else ""
        node = st.node
        gui_start_info.content = (
            f"**{'Library grasp' if not state['history'] else 'Current state'} #{node}** "
            f"({state['library'].category[node]} → {names}){steps}  \nε {eps:.3f} · fingertip gaps "
            + ", ".join(f"{g * 1e3:+.1f}" for g in gaps) + " mm"
        )
        show_goal_info()
        scene.set_status("Set the goal, then Find next step", GREY)

    def show_goal_info() -> None:
        graph = state["graph"]
        if graph is None or state["source"] is None:
            return
        st = graph.states[state["source"]]
        dp, dr = pose_errors(st.object_pose[None], state["library"].com_local, goal())
        p = params()
        gui_goal_info.content = (f"Goal: {dp[0] * 1e3:.1f} mm, {np.degrees(dr[0]):.1f}° from the current pose "
                                 f"({p.distance(dp[0], dr[0]):.1f} σ)")

    @control.on_update
    def _(_) -> None:
        show_goal_info()

    @gui_start_rank.on_update
    def _(_) -> None:
        if not state["syncing"] and state["library"] is not None and not state["busy"]:
            select_start(int(gui_start_rank.value))

    @gui_start_random.on_click
    def _(_) -> None:
        if state["library"] is not None and not state["busy"]:
            select_start(random.randrange(len(start_order())))

    @gui_goal_random.on_click
    def _(_) -> None:
        lib = state["library"]
        if lib is not None:
            tips = start_order()
            set_pose(control, lib.object_pose[tips[random.randrange(len(tips))]])
            show_goal_info()

    # ---------------- expansion ----------------
    def clear_results() -> None:
        state.update(expansion=None, edges=[], edge=None, frames=None)
        gui_summary.content = gui_edge_info.content = gui_table.content = gui_progress.content = ""
        gui_caption.content = ""
        state["syncing"] = True
        try:
            gui_edge.options = ["(none)"]
            gui_edge.disabled = gui_edge_rank.disabled = True
        finally:
            state["syncing"] = False
        gui_verify.disabled = gui_take.disabled = True
        if state["target_mesh"] is not None:
            state["target_mesh"].visible = False
        show_cloud()

    @gui_find.on_click
    def _(_) -> None:
        find_next_step()

    def find_next_step() -> None:
        graph: GaitGraph | None = state["graph"]
        if graph is None or state["source"] is None or state["busy"]:
            return
        graph.params = params()
        source, G = state["source"], goal()
        clear_results()
        state["stop"].clear()
        set_busy(True)
        scene.set_status("Expanding the gait graph …", AMBER)

        def work() -> None:
            try:
                ex = graph.expand(source, G, progress=lambda t: setattr(gui_progress, "content", t),
                                  stop=state["stop"])
                if state["source"] != source:
                    return
                state["expansion"] = ex
                n_verify = min(int(gui_auto_verify.value), len(ex.reachable))
                for k, e in enumerate(ex.reachable[:n_verify]):
                    if state["stop"].is_set():
                        break
                    gui_progress.content = f"Planning edge {k + 1} of {n_verify} with Bala's planner …"
                    graph.verify(e)
                # verified edges that hold first, then unverified ones, then those the planner rejected
                order = {True: 0, None: 1, False: 2}
                edges = sorted([e for e in ex.reachable], key=lambda e: (order[e.snopt], not e.goal_node, e.d_goal))
                state["edges"] = [e for e in edges if e.reachable]
                gui_progress.content = ""
                show_expansion(ex)
            except Exception as e:  # keep the UI alive
                scene.set_status(f"Search failed: {type(e).__name__}: {e}", RED)
            finally:
                set_busy(False)

        threading.Thread(target=work, daemon=True).start()

    @gui_stop.on_click
    def _(_) -> None:
        state["stop"].set()

    def show_expansion(ex: Expansion) -> None:
        lib = state["library"]
        edges = state["edges"]
        rejected = " · ".join(f"{n} {r}" for r, n in ex.rejected.most_common())
        moved = sum(1 for e in edges if e.reach.moved_pos > 1e-4 or e.reach.moved_rot > 1e-3)
        if ex.goal_reached:
            head = f"<span style='color:{GREEN}'>**The goal is reachable in one step.**</span>"
        elif edges:
            head = (f"**{len(edges)} reachable edges** with different contacts ({moved} move the object; the rest "
                    f"switch contacts where it is)")
        else:
            head = f"<span style='color:{AMBER}'>**No reachable edge.**</span> Try another start, a larger k or range."
        gui_summary.content = (
            f"{head}  \n{ex.poses_tried} poses tried ({ex.poses_reached} reached with the contacts held), "
            f"{len(ex.edges)} edges in {ex.seconds:.1f} s; {len(ex.goal_nodes)} grasps within k σ of the goal  \n"
            + (f"Rejected: {rejected}" if rejected else "")
        )
        labels = [edge_label(r, e) for r, e in enumerate(edges[:MAX_DROPDOWN])]
        state["labels"] = labels
        state["syncing"] = True
        try:
            gui_edge.options = labels or ["(none)"]
            gui_edge.disabled = not labels
            gui_edge_rank.max = max(1, len(edges) - 1)
            gui_edge_rank.disabled = len(edges) < 2
        finally:
            state["syncing"] = False
        show_table()
        show_cloud()
        if edges:
            select_edge(0)
        else:
            scene.set_status("No reachable edge from here", AMBER)

    def edge_label(r: int, e: Edge) -> str:
        lib = state["library"]
        mark = {True: "✓", False: "✗", None: "·"}[e.snopt]
        return (f"{r + 1}. {mark} #{e.target} {lib.category[e.target]} {describe(e)} · move "
                f"{e.reach.moved_pos * 1e3:.0f} mm {np.degrees(e.reach.moved_rot):.0f}° · goal {e.d_goal:.1f} σ")

    def show_table() -> None:
        lib, edges = state["library"], state["edges"]
        rows = ["| # | grasp | type | contacts | move mm | move ° | short of pose σ | to goal σ | ε after | "
                "clearance mm | planner |", "|---|---|---|---|---|---|---|---|---|---|---|"]
        for r, e in enumerate(edges[:TABLE_ROWS]):
            sw = e.switch
            rows.append(f"| {r + 1} | {e.target} | {lib.category[e.target]} | {describe(e)} | "
                        f"{e.reach.moved_pos * 1e3:.1f} | {np.degrees(e.reach.moved_rot):.1f} | {e.reach.d:.2f} | "
                        f"{e.d_goal:.1f} | "
                        f"{sw.eps_after:.3f} | {sw.min_clearance * 1e3:.1f} | {({True: '✓', False: '✗', None: '–'})[e.snopt]} |")
        gui_table.content = "\n".join(rows) if edges else ""

    def show_cloud() -> None:
        lib, graph = state["library"], state["graph"]
        if lib is None or graph is None or not gui_cloud.value:
            server.scene.remove_by_name("/library/edges")
            return
        colors = np.tile(np.array(STATE_COLORS["untested"], dtype=np.uint8), (len(lib), 1))
        sizes_big = np.zeros(len(lib), dtype=bool)
        ex: Expansion | None = state["expansion"]
        if ex is not None:
            for e in ex.edges:
                members = lib.pose_group == lib.pose_group[e.target]
                if e.reachable:
                    colors[members] = STATE_COLORS["reachable"]
                    sizes_big |= members
                elif not sizes_big[e.target]:
                    colors[members] = STATE_COLORS["unreachable"]
            colors[ex.goal_nodes] = STATE_COLORS["goal"]
        server.scene.add_point_cloud("/library/edges", lib.com.astype(np.float32), colors, point_size=0.0022,
                                     point_shape="circle")

    gui_cloud.on_update(lambda _: show_cloud())

    # ---------------- selected edge ----------------
    def select_edge(r: int) -> None:
        edges = state["edges"]
        if not edges:
            return
        r = int(np.clip(r, 0, len(edges) - 1))
        e = edges[r]
        state["edge"] = e
        state["syncing"] = True
        try:
            gui_edge_rank.value = r
            if r < len(state["labels"]):
                gui_edge.value = state["labels"][r]
        finally:
            state["syncing"] = False
        show_edge(e)

    def show_edge(e: Edge) -> None:
        lib, graph = state["library"], state["graph"]
        sw, re = e.switch, e.reach
        set_pose(state["target_mesh"], lib.object_pose[e.target])
        state["target_mesh"].visible = True
        planner = {True: f"<span style='color:{GREEN}'>✓ planned and the switch holds</span>",
                   False: f"<span style='color:{RED}'>✗ {e.reason}</span>",
                   None: "not planned yet (the move shown is the contact-holding kinematic path)"}[e.snopt]
        plan = ""
        if e.plan is not None:
            res = e.plan.result
            drift = max(e.plan.drift.values(), default=0.0) * 1e3
            plan = (f"  \nPlan: {'feasible' if res.feasible else 'infeasible'}, finger drift {drift:.1f} mm, "
                    f"{e.plan.solve_time:.2f} s ({e.plan.seed}, {res.solver})")
        gui_edge_info.content = (
            f"**To grasp #{e.target}** ({lib.category[e.target]}, {describe(e)}): "
            f"{'**a goal grasp**' if e.goal_node else f'{e.d_goal:.1f} σ from the goal'}  \n"
            f"Move: the object {re.moved_pos * 1e3:.1f} mm, {np.degrees(re.moved_rot):.1f}°; it ends "
            f"{re.dpos * 1e3:.1f} mm, {np.degrees(re.drot):.1f}° short of the grasp's pose ({re.d:.2f} σ), "
            f"contacts held to {re.finger_residual * 1e3:.2f} mm  \n"
            f"ε {sw.eps_before:.3f} → {sw.eps_during:.3f} (all touching) → **{sw.eps_after:.3f}** · finger clearance "
            f"≥ {sw.min_clearance * 1e3:.1f} mm  \nBala's planner: {planner}{plan}"
        )
        build_frames(e)
        gui_verify.disabled = state["busy"]
        gui_take.disabled = state["busy"] or not e.reachable
        player.set_length(len(state["frames"][0]))
        player.show(0)

    def build_frames(e: Edge) -> None:
        graph: GaitGraph = state["graph"]
        q_move, T_move = graph.move_frames(e)
        T_end = T_move[-1]
        sw = e.switch
        n_move = len(q_move)
        q = [*q_move, *sw.path]
        T = [*T_move, *([T_end] * len(sw.path))]
        captions = ["relaxed-rigidity move"] * n_move + [""] * len(sw.path)
        for caption, a, b in sw.phases:
            for k in range(a, b + 1):
                captions[n_move + k] = caption
        state["frames"] = (np.array(q), np.array(T), captions)
        st = graph.states[e.source]
        scene.set_fingers(sorted(set(st.fingers) | set(sw.new)))

    def show_frame(i: int) -> None:
        frames = state["frames"]
        if frames is None:
            return
        q, T, captions = frames
        with hand_lock:
            tips = hand.tip_transforms(q[i])[:, :3, 3]
        scene.show(q[i], T[i], tips)
        gui_caption.content = f"**{captions[i]}** (frame {i + 1} of {len(q)})"

    @gui_edge.on_update
    def _(_) -> None:
        if not state["syncing"] and gui_edge.value in state.get("labels", []):
            select_edge(state["labels"].index(gui_edge.value))

    @gui_edge_rank.on_update
    def _(_) -> None:
        if not state["syncing"]:
            select_edge(int(gui_edge_rank.value))

    @gui_verify.on_click
    def _(_) -> None:
        e = state["edge"]
        if e is None or state["busy"]:
            return
        set_busy(True)
        scene.set_status("Planning with Bala's planner …", AMBER)

        def work() -> None:
            try:
                state["graph"].verify(e)
                if state["edge"] is e:
                    show_edge(e)
                    labels = [edge_label(r, x) for r, x in enumerate(state["edges"][:MAX_DROPDOWN])]
                    state["labels"] = labels
                    state["syncing"] = True
                    try:
                        gui_edge.options = labels
                        gui_edge.value = labels[state["edges"].index(e)]
                    finally:
                        state["syncing"] = False
                    show_table()
                    scene.set_status("Planned; the switch holds" if e.snopt else f"Not feasible: {e.reason}",
                                     GREEN if e.snopt else RED)
            except Exception as ex:
                scene.set_status(f"Planning failed: {type(ex).__name__}: {ex}", RED)
            finally:
                set_busy(False)

        threading.Thread(target=work, daemon=True).start()

    @gui_take.on_click
    def _(_) -> None:
        take_step()

    def take_step() -> None:
        e: Edge | None = state["edge"]
        if e is None or not e.reachable or e.end is None:
            return
        graph: GaitGraph = state["graph"]
        key = graph.add_state(e.end)
        state["history"].append(e)
        state["source"] = key
        show_source()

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
            gui_object.value = name
        else:
            select_object(objects[name])
        return True

    @gui_load.on_click
    def _(_) -> None:
        load_mesh_file(gui_path.value)

    @gui_build.on_click
    def _(_) -> None:
        if state["entry"] is not None:
            build(state["entry"])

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
            gui_object.value = first.name
        else:
            select_object(first)
    else:
        set_lib_status(f"No YCB meshes in {ycb_root()}: {YCB_HINT}. Or load a mesh file.", AMBER)

    def wait_idle(timeout: float = 120.0) -> bool:
        t0 = time.time()
        time.sleep(0.05)
        while state["busy"] and time.time() - t0 < timeout:
            time.sleep(0.05)
        return not state["busy"]

    app = SimpleNamespace(
        server=server, state=state, scene=scene, control=control, client=client, player=player, goal=goal,
        select_start=select_start, find_next_step=find_next_step, select_edge=select_edge, take_step=take_step,
        wait_idle=wait_idle, show_frame=show_frame,
        gui=SimpleNamespace(
            object=gui_object, lib_status=gui_lib_status, start_rank=gui_start_rank, start_info=gui_start_info,
            goal_info=gui_goal_info, k=gui_k, budget=gui_budget, auto_verify=gui_auto_verify, find=gui_find,
            summary=gui_summary, edge=gui_edge, edge_rank=gui_edge_rank, edge_info=gui_edge_info, verify=gui_verify,
            take=gui_take, table=gui_table, caption=gui_caption,
        ),
    )
    if not block:
        return app
    print(f"in_grasp gait step demo (grasp library + Bala's planner, Allegro V5) on http://localhost:{server.get_port()}")
    try:
        while True:
            time.sleep(10.0)
    finally:
        client.close()
