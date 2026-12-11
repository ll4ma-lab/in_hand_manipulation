# Finger-gaiting ideas

A running log of ideas for finger gaiting with Lightning Grasp's grasp library and Bala's in-grasp planner.

Starting point: the goal-search demo (`uv run in-grasp-demo --goal-search`,
[viz/goal_search.py](in_grasp_py/src/in_grasp/viz/goal_search.py), search in
[grasp_library.py](in_grasp_py/src/in_grasp/grasp_library.py)). It treats an object's grasps (3 or 4 fingertips,
with or without the palm) as a library of in-hand object poses and lists the grasps whose object pose is within
k standard deviations of a goal pose.

Template for new entries:

```
### <Idea name>
- **Idea:**
- **Why:**
- **Next step:**
- **Status:** idea | prototyping | done | dropped
```

---

## Observations so far

From the first apple library (Allegro V5, grasps.yaml defaults, every filtered grasp kept, 2026-12-11):

| grasp set | grasps | palm touches | object poses |
|---|---|---|---|
| 3 fingertips | 2668 | 0% | 99 |
| 3 fingertips, palm allowed | 1386 | 30% | 116 |
| 4 fingertips | 1575 | 0% | 105 |
| 4 fingertips, palm allowed | 623 | 24% | 109 |

- **6252 grasps, but only 322 distinct object poses.** Lightning Grasp solves many contact sets for each object
  pose it samples (up to ~70 grasps share one pose). Pose coverage is set by `batch_outer`, not by the grasp count.
- **The poses are sparse.** A pose's nearest other pose is typically 15 mm and 40° away (median d = 4σ at
  σ = 5 mm / 15°; 3σ comparing only the z-axis tilt). Only 3% of poses have a neighbour within 2σ. So a goal
  search usually returns one pose held by many different grasps, or nothing.
- The four sets share no exact pose: each run samples its own poses.
- Grasps that share a pose are free "regrasp at a fixed pose" candidates: same object pose, different contacts.
- Palm-allowed runs need `batch_inner` 64 on the V5 (128 runs out of GPU memory); the demo sets this.
  Only about a quarter of their grasps actually touch the palm.

## Step 1: one gait step (prototype, 2026-12-11)

`uv run in-grasp-demo --gait-step` ([viz/gait_step.py](in_grasp_py/src/in_grasp/viz/gait_step.py), core in
[gait_graph.py](in_grasp_py/src/in_grasp/gait_graph.py)). From a start grasp it picks a library grasp whose pose
the start can reach with relaxed rigidity and whose contact set is different, moves there, then switches contacts.

- **Lazy graph over the fixed library.** Nodes are library grasps. An edge i → j is computed only when asked and
  then cached. It holds: reachable or not, the reason if not, the reached pose and joints, the contact switch and the
  end state. Pose reachability (`closest_rigid`, contacts held, reached pose within kσ of j's pose) is computed once
  per (start, distinct pose) and shared by every grasp at that pose. An expansion first tries the grasps near the
  final goal, then the nearest poses up to a budget. Reachable edges are ranked by how close they get the object to
  the final goal.
- **Contact switch is kinematic, in Python.** Bala's `FingerRelocation` / `HandCollision` are V4-only. For the
  incoming finger: IK to contact first, then to a pre-contact point along the normal. For the outgoing finger: lift
  along the normal, then move to the library's free-finger joints. Clearance comes from the SDF on points sampled
  from the finger's collision meshes. Ferrari–Canny is checked before, during and after the switch. The palm is not
  modelled, so only fingertip grasps are nodes.
- **SNOPT check.** The top 5 edges, or any edge on request, are planned with rr_const (seeded by `rigid_path`), and
  the switch is redone from the planned end. The edges checked so far came out feasible with 0 mm drift.
- **What it found on the apple, k = 2 (σ = 5 mm / 15°), 30 random fingertip starts:** 29/30 starts have a reachable
  edge, but only 4/30 have one that moves the object to a *different* library pose. The rest are contact switches
  at the start's own pose. The cause is the sparse library: the nearest other pose is ~4σ away. RR moves do hold
  their contacts toward those poses but end a median 4.6σ short. Loosening k helps: 10/30 starts move to another pose
  at k = 3, 17/30 at k = 4 and 21/30 at k = 5.
- Most rejected candidates fail IK for the incoming finger. These are real misses: the library contact point is
  4.6–6.5 mm (median) out of the finger's reach once the staying fingers have moved.
- Expansions take 0.2–5 s. A gait is "Make this the start" and then "Find next step" again; step 2 already finds
  edges from a step-1 end state.
- **Next:** densify poses near the RR-reachable set (rather than near the goal). Let the incoming finger take any
  nearby surface point, not only the library's. Add palm switches. Search over several steps (A* on the lazy graph).

## Seed ideas

### Chain the goal search with Bala's in-grasp planner
- **Idea:** The in-grasp planner moves the object 1–2 cm with its contacts held; the library gives grasps at
  poses ~15 mm / 40° apart. A gait alternates them: plan an in-grasp move toward a library pose, switch to a grasp
  at that pose (finger lift/place), plan the next in-grasp move.
- **Why:** Neither piece reaches far goals alone; together they can step through the library.
- **Next step:** From a candidate grasp, run `closest_rigid` / the planner toward neighbouring library poses and
  record which pairs connect.
- **Status:** prototyping (see Step 1 above)

### Grasp graph: gait transitions as edges
- **Idea:** Nodes are library grasps. Connect two grasps at the same object pose whose contact sets differ by
  one finger (4f → 3f is "lift a finger", 3f → 4f "place a finger"); the same for adding or removing the palm.
  Add in-grasp planner moves as edges between different poses.
- **Why:** The discrete skeleton of finger gaiting.
- **Next step:** Match contacts by finger and contact point on the object (within a few mm), and count edges.
- **Status:** prototyping (see Step 1 above)

### Drop a finger from 4-fingertip grasps
- **Idea:** For every 4f grasp, check the four 3-finger subsets (same q, same object pose, one finger lifted) for
  force closure. The ones that pass are exact 4 → 3 transitions without new synthesis. The thumb must stay.
- **Why:** The 3f and 4f sets never share an exact pose, so this is the cheap way to get transitions.
- **Next step:** Ferrari–Canny on the subsets of `contact_pos` / `contact_normal` (a numpy port of
  lygra's `ferrari_canny`, or have the worker return per-subset ε).
- **Status:** idea

### Shortest path from start pose to goal pose
- **Idea:** Dijkstra/A* over the grasp graph from the current grasp to any goal-search candidate. Edge costs from
  joint motion, the smallest ε along the edge and the number of contact switches.
- **Why:** Turns "which goal states exist" into "how do I get there".
- **Next step:** Needs the graph edges above.
- **Status:** idea

### Denser poses near the goal
- **Idea:** When no library pose is within kσ, run Lightning Grasp again with the canonical box
  (`hand.canonical_box` in grasps.yaml) shrunk around the goal, and/or a larger `batch_outer`.
- **Why:** The library is sparse (see above); dense sampling near the goal fills the gap.
- **Next step:** A "densify around goal" button that passes a goal-centred box as a grasp-config override.
- **Status:** idea

### Object symmetry
- **Idea:** Symmetry-aware pose distances. The demo's "tilt of the object's z axis" mode covers objects symmetric
  about z (the apple); generalize to discrete symmetries (boxes, cylinders' end flips).
- **Why:** For symmetric objects many "different" poses reach the same task goal.
- **Next step:** Store each object's symmetry group next to its mesh; take the minimum distance over it.
- **Status:** idea

### Transition feasibility
- **Idea:** Check each graph edge: interpolate q, check hand–object collision (in_grasp.collision / the SDF) and
  that the remaining contacts stay in force closure while a finger lifts.
- **Why:** An edge is only useful if a real hand can execute it.
- **Next step:** Batch-check edges with HandModel FK and SignedDistanceGrid.
- **Status:** idea

### Gravity and hand orientation
- **Idea:** Score finger-lifted (3-contact) states by whether they hold the object against gravity for a given hand
  orientation, not just force closure.
- **Why:** Palm up vs palm down changes which intermediate states are safe.
- **Next step:** A gravity-wrench feasibility check (LP over the friction cones).
- **Status:** idea

---

## My ideas

<!-- Add new ideas below using the template above. -->
