"""Grasp demo, the main demo: Lightning Grasp grasps as the start of Bala's in-grasp planner (Allegro V5).

1. Pick an object (hand-sized YCB objects, Bala's ten first, or a mesh file).
2. Its grasps come from the cache, or Lightning Grasp generates them (:mod:`in_grasp.grasps`).
3. Pick a grasp: the hand and object show it, with its contacts.
4. Drag the gizmo to a goal pose; the planner moves the object there from that grasp, the object
   following the thumb, and the Result folder reports, for each contact fingertip, how far it drifted
   from its place on the object and its gap to the surface, flagging lost or penetrating contacts.

Bala's methods move the object rigidly with the thumb tip and hold the other contact fingertips near
their places with the relaxed-rigidity constraint (rr_const): within the **finger drift limit**, 5 mm by
default (``planner.yaml``). His own rr weights allow 44.7 mm, which is why his plans could leave the
surface. With the contacts held, a grasp reaches the poses its thumb can carry the object to *and* its
other contact fingers can follow within their joint limits: often only millimetres to a centimetre or two
on the V5. Each plan is seeded with the joints that carry the object to the nearest such pose
(:func:`in_grasp.rigid.closest_rigid`), and the Goal folder says how far that pose is from the goal.
"Random reachable goal" picks a goal the fingers can follow (``reachable_goal`` in ``planner.yaml``).

Settings: ``planner.yaml`` and ``grasps.yaml`` (:mod:`in_grasp.config`), or files passed with
``--planner-config`` and ``--grasp-config``.

The hand, Lightning Grasp and the planner share one model, the lab's Allegro V5 (:data:`in_grasp.hand.ALLEGRO_V5`).
"""

from __future__ import annotations

import dataclasses
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import trimesh
import viser

from ..config import GraspSettings, PlannerSettings
from ..grasps import SORT_KEYS, GraspGenerationError, GraspSet, LightningGrasp
from ..hand import ALLEGRO_V5, FINGERS
from ..kinematics import THUMB, HandModel, pose_error, wxyz_position_to_matrix
from ..objects import ObjectEntry, catalog
from ..paths import YCB_HINT, ycb_root
from ..planner import DRIFT_LIMITED_VARIANTS, Planner, drift_limit
from ..rigid import RigidPose, closest_rigid, follow_thumb, rigid_path, roll_limit
from ..sdf import SignedDistanceGrid
from .common import AMBER, GREEN, GREY, RED, HandScene, Player, set_pose
from .planning import LatestWins, PlanJob, PlannerControls, PlanOutcome, format_result, frames, solve

CONTACT_COLOR = (230, 40, 160)
NORMAL_LENGTH = 0.015
DRIFT_SLACK_MM = 0.1  # a drift this far past the limit still counts as held (the solver's own tolerance)


@dataclass(eq=False)
class Selection:
    """The selected grasp; a plan is kept only while its selection is current (compared by identity)."""

    entry: ObjectEntry
    grasps: GraspSet
    index: int


def _contact_report(out: PlanOutcome, sdf: SignedDistanceGrid | None, radius: float, drift_limit_mm: float | None,
                    gap_mm: float) -> tuple[str, list[str]]:
    """The Result folder's contact table: each contact fingertip's largest drift from its place on the object
    (relative to the thumb; the thumb carries the object) and its gap to the surface (+ gap, − penetration)
    at the start and end. A fingertip whose gap grows by more than ``gap_mm`` lost contact, one whose gap
    shrinks by more presses in; the change counts, not the gap itself, since Lightning Grasp leaves contacts
    up to ``max_contact_error_mm`` off the surface. Returns the markdown and the problems found
    ("middle: lost contact", ...)."""
    rows, problems = [], []
    for f in out.request.fingers:
        name = FINGERS[f]
        drift = out.drift.get(f)
        gaps = []
        if sdf is not None:
            for k in (0, len(out.q) - 1):
                p = np.linalg.inv(out.T_obj[k]) @ np.append(out.tip_pos[k, f], 1.0)
                gaps.append((float(sdf(p[:3])[0]) - radius) * 1e3)
        issue = ""
        if drift is not None and drift_limit_mm is not None and drift * 1e3 > drift_limit_mm + DRIFT_SLACK_MM:
            issue = "drifted"
        if gaps and gaps[1] - gaps[0] > gap_mm:
            issue = "lost contact"
        elif gaps and gaps[1] - gaps[0] < -gap_mm:
            issue = "penetrating"
        if issue:
            problems.append(f"{name}: {issue}")
        cells = [
            f"{name}{' (rigid)' if f == THUMB else ''}",
            "—" if drift is None else f"{drift * 1e3:.1f}",
            *([f"{g:+.1f}" for g in gaps] if gaps else ["?", "?"]),
            f"<span style='color:{RED}'>{issue}</span>" if issue else f"<span style='color:{GREEN}'>held</span>",
        ]
        rows.append("| " + " | ".join(cells) + " |")
    limit = "no limit (not rr_const)" if drift_limit_mm is None else f"limit {drift_limit_mm:.1f} mm"
    md = (
        f"\n\n**Contacts** (drift from its place, {limit}; surface gap + / penetration −, flagged when it "
        f"changes by more than {gap_mm:.1f} mm)\n\n| finger | drift (mm) | gap start | gap end | |\n|---|---|---|---|---|\n"
        + "\n".join(rows)
    )
    return md, problems


def run_grasp_demo(
    host: str = "0.0.0.0",
    port: int = 8090,
    variant: str | None = None,
    object_name: str | None = None,
    client: LightningGrasp | None = None,
    block: bool = True,
    settings: PlannerSettings | None = None,
    grasp_settings: GraspSettings | None = None,
) -> SimpleNamespace | None:
    """Start the grasp demo. ``settings`` defaults to ``planner.yaml`` (``variant`` overrides its variant);
    ``client`` to a :class:`LightningGrasp` with ``grasp_settings`` (default ``grasps.yaml``); the tests pass
    a stub. With ``block=False`` return the server, GUI handles, workers and state instead of serving forever."""
    settings = settings if settings is not None else PlannerSettings.load()
    if variant is not None:
        settings = dataclasses.replace(settings, variant=variant)
    variant = settings.variant
    hand = HandModel(ALLEGRO_V5)
    planners: dict[str, Planner] = {variant: Planner(variant=variant, hand=ALLEGRO_V5)}  # fails early if not built
    client = client if client is not None else LightningGrasp(settings=grasp_settings)
    synthesis = getattr(getattr(client, "settings", None), "synthesis", None) or GraspSettings.load().synthesis
    objects: dict[str, ObjectEntry] = {e.name: e for e in catalog()}

    server = viser.ViserServer(host=host, port=port, verbose=False)
    control = server.scene.add_transform_controls("/goal_control", scale=0.07, line_width=2.0)
    scene = HandScene(server, hand, goal_parent="/goal_control")

    state: dict = {"entry": None, "grasps": None, "selection": None, "outcome": None, "dragging": False}
    lock = threading.Lock()
    sdfs: dict[Path, SignedDistanceGrid] = {}
    contact_handles: list = []

    def get_planner(name: str) -> Planner:
        if name not in planners:
            planners[name] = Planner(variant=name, hand=ALLEGRO_V5)
        return planners[name]

    def show_frame(i: int) -> None:
        with lock:
            out = state["outcome"]
            if out is not None:
                scene.show(out.q[i], out.T_obj[i], out.tip_pos[i])

    # ---------------- GUI ----------------
    with server.gui.add_folder("Object"):
        gui_object = server.gui.add_dropdown("Object", list(objects) or ["(no YCB meshes)"])
        gui_path = server.gui.add_text("Mesh file", "", hint="A mesh in metres (anything trimesh loads)")
        gui_load = server.gui.add_button("Load mesh file")
        n_options = sorted({"3", "4", str(synthesis.n_contact)})
        gui_ncontact = server.gui.add_dropdown(
            "Fingers in contact", n_options, initial_value=str(synthesis.n_contact),
            hint="Lightning Grasp's n_contact; 3 includes the thumb",
        )
        gui_palm = server.gui.add_checkbox(
            "Allow palm contact", synthesis.palm_contacts, hint="Bala's methods move the object with the fingertips only"
        )
        gui_generate = server.gui.add_button("Generate grasps")
        gui_object_status = server.gui.add_markdown("")
    with server.gui.add_folder("Grasp"):
        gui_sort = server.gui.add_dropdown("Sort by", list(SORT_KEYS), initial_value="epsilon")
        gui_rank = server.gui.add_slider("Rank", min=0, max=1, step=1, initial_value=0, disabled=True)
        gui_grasp_info = server.gui.add_markdown("")
        gui_contacts = server.gui.add_checkbox("Show contacts", True)
    with server.gui.add_folder("Goal"):
        gui_reset = server.gui.add_button("Reset goal to the grasp pose")
        gui_reachable = server.gui.add_button(
            "Random reachable goal",
            hint="A goal the thumb can carry the object to with every other contact finger following it exactly",
        )
        gui_goal_info = server.gui.add_markdown("Drag the gizmo to set the goal pose; the plan runs on release.")
    controls = PlannerControls(
        server, scene, get_planner, settings, finger_hint="Set from the grasp's contacts; the thumb always plans",
        rigidity=True,
    )
    with server.gui.add_folder("Result"):
        gui_result = server.gui.add_markdown("")
    with server.gui.add_folder("Playback"):
        player = Player(server, show_frame, lambda: float(gui_duration.value) / max(1, player.n - 1), label="Frame")
        gui_duration = server.gui.add_slider("Duration (s)", min=0.2, max=5.0, step=0.1, initial_value=1.5)
        gui_autoplay = server.gui.add_checkbox("Animate after plan", True)
    scene.add_display_folder()

    def set_object_status(text: str, color: str = GREY) -> None:
        gui_object_status.content = f"<span style='color:{color}'>{text}</span>"

    # ---------------- contacts ----------------
    def clear_contacts() -> None:
        for h in contact_handles:
            h.remove()
        contact_handles.clear()

    def draw_contacts(sel: Selection) -> None:
        """Contact points and inward normals, in the object frame so they ride with the object."""
        clear_contacts()
        gs, i = sel.grasps, sel.index
        T_inv = np.linalg.inv(gs.object_pose[i])
        pos = (T_inv[:3, :3] @ gs.contact_pos[i].T).T + T_inv[:3, 3]
        nrm = (T_inv[:3, :3] @ gs.contact_normal[i].T).T
        for k, p in enumerate(pos):
            contact_handles.append(server.scene.add_icosphere(
                f"/object/contacts/{k}", radius=0.0025, color=CONTACT_COLOR, position=p, visible=gui_contacts.value
            ))
        contact_handles.append(server.scene.add_line_segments(
            "/object/contacts/normals", points=np.stack([pos - nrm * NORMAL_LENGTH, pos], axis=1).astype(np.float32),
            colors=CONTACT_COLOR, thickness=0.0006, visible=gui_contacts.value,
        ))

    # ---------------- planning ----------------
    def request_plan(animate: bool = True) -> None:
        sel = state["selection"]
        if sel is None:
            return
        gs, i = sel.grasps, sel.index
        req = controls.make_request(gs.q[i], gs.object_pose[i], wxyz_position_to_matrix(control.wxyz, control.position))
        controls.plan.disabled = True
        scene.set_status("Planning …", AMBER)
        worker.submit(controls.make_job(sel, req, animate))

    def sdf_for(entry: ObjectEntry) -> SignedDistanceGrid | None:
        if entry.grasp_mesh not in sdfs:
            try:
                sdfs[entry.grasp_mesh] = SignedDistanceGrid.cached(entry.grasp_mesh)
            except Exception:
                return None
        return sdfs[entry.grasp_mesh]

    def run_job(job: PlanJob) -> None:
        controls.plan.disabled = True
        try:
            planner = get_planner(job.variant)
            req = job.request
            if job.animate:  # not while the gizmo is dragged in Live mode: the fit takes ~0.2-0.5 s
                roll_max = roll_limit(float(req.weights[0])) if job.variant in DRIFT_LIMITED_VARIANTS else None
                rigid = closest_rigid(planner, req.init_joints, req.object_pose, req.desired_object_pose,
                                      req.fingers, roll_max)
                seed = None
                if controls.seed_mode() == "rigid_ik":
                    seed = rigid_path(planner, req.init_joints, rigid.q, req.fingers, req.T)
                job = dataclasses.replace(job, rigid=rigid, rigid_seed=seed)
            out = solve(planner, job, state["outcome"])
        except Exception as e:
            if job.key is state["selection"]:
                scene.set_status(f"Planning failed: {e}", RED)
            return
        finally:
            controls.plan.disabled = False
        if job.key is not state["selection"]:
            return  # the grasp changed while solving
        res = out.result
        with lock:
            state["outcome"] = out
        scene.set_fingers(job.request.fingers)
        scene.set_path(res.obj_traj[:, :3, 3])
        limit = drift_limit_for(job)
        report, problems = _contact_report(out, sdf_for(job.key.entry), ALLEGRO_V5.tip_radius, limit,
                                           controls.settings.contact_check.surface_gap_mm)
        gui_result.content = format_result(out) + report
        show_goal_info(out.rigid)
        if not res.feasible:
            scene.set_status(f"Plan violates constraints (max {res.max_constraint_violation:.1e})", AMBER)
        elif problems:
            scene.set_status(f"Planned ({out.seed}), but {'; '.join(problems)}", AMBER)
        elif not res.converged:
            scene.set_status(f"Feasible plan, contacts held; solver ended with {res.status_text}", AMBER)
        else:
            scene.set_status(f"Planned in {out.wall_time:.2f} s ({out.seed}); contacts held", GREEN)
        player.set_length(len(out.q))
        if job.animate and gui_autoplay.value:
            player.play(start=0)
        else:
            player.show(len(out.q) - 1)

    worker = LatestWins(run_job)

    # ---------------- selection ----------------
    def lg_params() -> dict:  # the GUI's overrides of the grasp settings
        return dict(n_contact=int(gui_ncontact.value), palm_contacts=bool(gui_palm.value))

    def drift_limit_for(job: PlanJob) -> float | None:
        """The drift limit ``job`` was planned with (mm), None if its variant doesn't limit drift."""
        if job.variant not in DRIFT_LIMITED_VARIANTS:
            return None
        return drift_limit(float(job.request.weights[1])) * 1e3

    def show_goal_info(rigid: RigidPose | None = None) -> None:
        sel = state["selection"]
        if sel is None:
            return
        T0 = sel.grasps.object_pose[sel.index]
        dp, dr = pose_error(T0, wxyz_position_to_matrix(control.wxyz, control.position))
        text = f"Goal: {dp * 1e3:.1f} mm, {np.degrees(dr):.1f}° from the grasp pose"
        if rigid is not None:
            text += (f"  \nNearest pose with every contact held: {rigid.position_error * 1e3:.1f} mm, "
                     f"{np.degrees(rigid.rotation_error):.1f}° from the goal")
            if not rigid.holds_contacts:
                text += f" (a finger can't follow: {rigid.finger_residual * 1e3:.1f} mm off)"
        gui_goal_info.content = text

    def select_grasp(rank: int) -> None:
        gs: GraspSet | None = state["grasps"]
        if gs is None or len(gs) == 0:
            return
        i = int(gs.order(gui_sort.value)[int(np.clip(rank, 0, len(gs) - 1))])
        sel = Selection(state["entry"], gs, i)
        player.stop()
        with lock:
            state.update(selection=sel, outcome=None)
        player.set_length(0)
        scene.clear_path()
        gui_result.content = ""
        fingers = [f for f in range(4) if gs.fingers[i, f]]
        controls.set_fingers(fingers)
        scene.set_fingers(fingers)
        T0 = gs.object_pose[i]
        set_pose(control, T0)
        T_obj, tip_pos = frames(get_planner(controls.variant.value), gs.q[i][None], T0)
        scene.show(gs.q[i], T_obj[0], tip_pos[0])
        draw_contacts(sel)
        m = gs.metrics
        gui_grasp_info.content = (
            f"**{gs.label(i)}** (rank {rank + 1} of {len(gs)})  \n"
            f"ε {m['epsilon'][i]:.3f} · contact-finger joint margin {m['contact_margin'][i]:.0%} · "
            f"all joints {m['joint_margin'][i]:.0%}  \n"
            f"Contact error {m['contact_error_mm'][i]:.1f} mm · centroid–COM {m['com_offset_mm'][i]:.0f} mm"
        )
        show_goal_info()
        scene.set_status("Drag the gizmo to set a goal", GREY)

    def set_grasps(entry: ObjectEntry, gs: GraspSet | None, note: str = "") -> None:
        with lock:
            state.update(entry=entry, grasps=gs, selection=None, outcome=None)
        player.set_length(0)
        clear_contacts()
        scene.clear_path()
        gui_result.content = ""
        gui_generate.label = "Regenerate grasps" if gs is not None else "Generate grasps"
        if gs is None or len(gs) == 0:
            gui_rank.disabled = True
            gui_grasp_info.content = ""
            return
        gui_rank.max = max(1, len(gs) - 1)
        gui_rank.disabled = len(gs) < 2
        meta = gs.meta
        set_object_status(
            f"{len(gs)} grasps ({meta.get('n_raw', '?')} from Lightning Grasp before filtering; "
            f"{note or 'cached'})", GREEN
        )
        if gui_rank.value != 0:
            gui_rank.value = 0  # its callback selects
        else:
            select_grasp(0)

    generation = {"busy": False}

    def generate(entry: ObjectEntry, force: bool) -> None:
        """Generate (or redraw) grasps in the background; a result for an object no longer shown is kept
        in the cache only."""
        if generation["busy"]:
            return
        reason = client.unavailable_reason()
        if reason:
            set_object_status(f"Can't generate grasps: {reason}", RED)
            return
        generation["busy"] = True
        gui_generate.disabled = True
        params = lg_params()
        set_object_status("Generating grasps with Lightning Grasp … (the first run also prepares the hand, "
                          "about 10 s)", AMBER)

        def work() -> None:
            t0 = time.perf_counter()
            try:
                gs = client.generate(entry.grasp_mesh, force=force, **params)
            except GraspGenerationError as e:
                if state["entry"] is entry:
                    set_object_status(str(e).replace("\n", "  \n"), RED)
                return
            except Exception as e:  # keep the UI alive
                if state["entry"] is entry:
                    set_object_status(f"Grasp generation failed: {e}", RED)
                return
            finally:
                generation["busy"] = False
                gui_generate.disabled = False
            if state["entry"] is entry and lg_params() == params:
                set_grasps(entry, gs, f"generated in {time.perf_counter() - t0:.1f} s")

        threading.Thread(target=work, daemon=True).start()

    def select_object(entry: ObjectEntry) -> None:
        player.stop()
        scene.set_object(f"{entry.name}:{entry.display_mesh}", np.eye(4),
                         mesh=lambda: trimesh.load(entry.display_mesh, force="mesh"))
        scene.set_status("", GREY)
        gs = client.cached(entry.grasp_mesh, **lg_params())
        set_grasps(entry, gs)
        if gs is None:
            # nothing to show until grasps exist: the object alone, at the palm's front
            T = np.eye(4)
            T[:3, 3] = (0.09, 0.0, 0.0)
            set_pose(scene.obj_frame, T)
            set_pose(control, T)
            reason = client.unavailable_reason()
            if reason:
                set_object_status(f"No cached grasps, and {reason}", AMBER)
            else:
                generate(entry, force=False)

    # ---------------- callbacks ----------------
    @control.on_update
    def _(event) -> None:
        if event.phase == "start":
            state["dragging"] = True
            player.stop()
        elif event.phase == "update":
            show_goal_info()
            if controls.live.value and state["dragging"]:
                request_plan(animate=False)
        else:
            state["dragging"] = False
            show_goal_info()
            request_plan(animate=True)

    @gui_object.on_update
    def _(_) -> None:
        entry = objects.get(gui_object.value)
        if entry is not None and entry is not state["entry"]:
            select_object(entry)

    def load_mesh_file(path: str) -> bool:
        try:
            entry = ObjectEntry.from_path(path.strip())
        except Exception as e:
            set_object_status(f"Can't load that mesh: {e}", RED)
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

    for gui in (gui_ncontact, gui_palm):

        @gui.on_update
        def _(_) -> None:
            if state["entry"] is not None:
                select_object(state["entry"])

    @gui_generate.on_click
    def _(_) -> None:
        if state["entry"] is not None:
            generate(state["entry"], force=state["grasps"] is not None)

    @gui_rank.on_update
    def _(_) -> None:
        select_grasp(int(gui_rank.value))

    @gui_sort.on_update
    def _(_) -> None:
        if gui_rank.value != 0:
            gui_rank.value = 0
        else:
            select_grasp(0)

    @gui_contacts.on_update
    def _(_) -> None:
        for h in contact_handles:
            h.visible = gui_contacts.value

    @gui_reset.on_click
    def _(_) -> None:
        sel = state["selection"]
        if sel is not None:
            set_pose(control, sel.grasps.object_pose[sel.index])
            show_goal_info()
            request_plan(animate=True)

    rng = np.random.default_rng()

    def reachable_goal() -> np.ndarray | None:
        """Move the gizmo to a random pose the grasp reaches with its contacts held (the thumb moves by a
        random step and every other contact finger can follow it), and plan. None if no try worked."""
        sel = state["selection"]
        if sel is None:
            return None
        cfg = controls.settings.reachable_goal
        planner = get_planner(controls.variant.value)
        q0, T0 = sel.grasps.q[sel.index], sel.grasps.object_pose[sel.index]
        fingers = controls.selected_fingers()
        thumb = slice(4 * THUMB, 4 * THUMB + 4)
        thumb0_inv = np.linalg.inv(planner.fingertip_pose(q0, THUMB))
        for _ in range(cfg.tries):
            step = rng.uniform(*cfg.thumb_step_rad)
            q1 = q0.copy()
            q1[thumb] = np.clip(q0[thumb] + rng.uniform(-step, step, 4), hand.lower[thumb], hand.upper[thumb])
            _, residual = follow_thumb(planner, q0, q1, fingers)
            if residual * 1e3 <= cfg.max_finger_residual_mm:
                T1 = planner.fingertip_pose(q1, THUMB) @ thumb0_inv @ T0
                set_pose(control, T1)
                show_goal_info()
                request_plan(animate=True)
                return T1
        gui_goal_info.content = (
            f"No goal found in {cfg.tries} tries that every contact finger can follow: this grasp's fingers are "
            "near their joint limits. Try another grasp (Sort by: joint margin of the contact fingers)."
        )
        return None

    @gui_reachable.on_click
    def _(_) -> None:
        reachable_goal()

    @controls.plan.on_click
    def _(_) -> None:
        request_plan(animate=True)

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
        set_object_status(f"No YCB meshes in {ycb_root()}: {YCB_HINT}. Or load a mesh file.", AMBER)

    app = SimpleNamespace(
        server=server, state=state, scene=scene, worker=worker, player=player, control=control,
        planners=planners, client=client, objects=objects, request_plan=request_plan, select_grasp=select_grasp,
        controls=controls, settings=settings,
        load_mesh_file=load_mesh_file, reachable_goal=reachable_goal, generation=generation,
        generate=lambda force=True: generate(state["entry"], force) if state["entry"] is not None else None,
        gui=SimpleNamespace(
            object=gui_object, path=gui_path, load=gui_load, n_contact=gui_ncontact, palm=gui_palm,
            generate=gui_generate, object_status=gui_object_status, sort=gui_sort, rank=gui_rank,
            grasp_info=gui_grasp_info, contacts=gui_contacts, reset=gui_reset, reachable=gui_reachable,
            goal_info=gui_goal_info,
            variant=controls.variant, preset=controls.preset, weights=controls.weights, fingers=controls.fingers,
            T=controls.T, warm=controls.warm, live=controls.live, plan=controls.plan, solver=controls.solver,
            time_limit=controls.time_limit, result=gui_result, autoplay=gui_autoplay, status=scene.gui_status,
            drift=controls.drift, seed=controls.seed, save=controls.save, saved=controls.saved,
        ),
    )
    if not block:
        return app
    print(f"in_grasp grasp demo (Lightning Grasp + in-grasp planner, Allegro V5) on http://localhost:{server.get_port()}")
    try:
        while True:
            time.sleep(10.0)
    finally:
        client.close()
