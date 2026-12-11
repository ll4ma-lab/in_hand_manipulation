# In-Hand Manipulation

Balakumar Sundaralingam's relaxed-rigidity in-grasp manipulation planner and finger-gaiting code for the Allegro hand (LL4MA Lab, University of Utah, 2015–2020), running on Python 3 without ROS, with live [viser](https://viser.studio) demos.

- **The grasp demo (main demo).** [Lightning Grasp](../lightning-grasp) generates fingertip grasps on an object; you pick one, drag a goal pose, and Bala's planner moves the object there from that grasp.
- **One hand model.** Lightning Grasp, the planner and the viewers all use one URDF: the lab's Allegro V5 right hand, the same hand as the Med 14 robot in `builder` and play2perfect ([in_grasp_py/src/in_grasp/assets/allegro_v5/](in_grasp_py/src/in_grasp/assets/allegro_v5/NOTICE.md)). Bala's Allegro V4 is kept only to reproduce his benchmark.
- **The in-grasp planner.** Bala's C++ method sources are compiled unmodified and called from Python. With SNOPT, it reproduces his published benchmark.
- **Bala's 2017 finger-gaiting loop.** It runs with his own C++ servers.
- **Code layout.** The Python 3 code is in [in_grasp_py/](in_grasp_py/). The rest of the repo is the original ROS 1 code ([overview below](#legacy-code), [details in LEGACY.md](LEGACY.md)).

## Install

Ubuntu 22.04 with [uv](https://docs.astral.sh/uv/getting-started/installation/). No conda or ROS is needed.

```bash
sudo apt install build-essential gfortran libeigen3-dev libboost-all-dev libtbb-dev \
  liborocos-kdl-dev liburdfdom-dev libmumps-seq-dev liblapack-dev \
  libfcl-dev liboctomap-dev libpcl-dev libopenmpi-dev
git clone git@github.com:ll4ma-lab/in_hand_manipulation.git
cd in_hand_manipulation
uv sync
uv run in-grasp-fetch-ycb   # the YCB object meshes, into assets/ycb/ (git-ignored)
```

The first `uv sync` takes about 1.5 minutes. It builds the C++ planner, plus three pinned libraries Ubuntu doesn't provide (IPOPT 3.14, pagmo2 and the SNOPT plugin), into `in_grasp_py/_skbuild/`. Later runs reuse them, and rebuild only when C++ sources change.

`in-grasp-fetch-ycb` downloads the YCB `google_16k` meshes the demos and tests use (78 objects, about 670 MB, under a minute on a fast connection) from the lab's Hugging Face dataset [ll4ma-lab/ycb-fixed-meshes](https://huggingface.co/datasets/ll4ma-lab/ycb-fixed-meshes) (CC BY 4.0), at a pinned revision, checking every file's hash. They go to `assets/ycb/`, which `.gitignore` excludes, so they can't be committed by accident. A rerun fetches only what's missing; `--no-textures` skips the textures (about 140 MB, objects drawn untextured) and `--verify` re-hashes what's there. To use a copy elsewhere, set `IN_GRASP_YCB_ROOT` to its folder of `<ycb id>/google_16k/`. Without the meshes, the grasp demo still takes a mesh file, the benchmark demo draws objects as axes, and the tests that need them skip.

### Lightning Grasp (for the grasp demo)

The grasp demo gets its grasps from [Lightning Grasp](../lightning-grasp), which needs its own environment (Python 3.9, PyTorch, a CUDA GPU). Clone it next to this repo and set it up once:

```bash
cd ../lightning-grasp && uv sync && cd -
```

The demo starts Lightning Grasp's interpreter in a worker process. `LIGHTNING_GRASP_ROOT` and `LIGHTNING_GRASP_PYTHON` point at another checkout or interpreter. Grasps are cached in `~/.cache/in_grasp/grasps`, so cached objects work without a GPU. `uv run in-grasp-grasps --objects benchmark` precomputes them; the first object takes about 25 s (preparing the hand), later ones 3–12 s.

### Optional extras

- **SNOPT.** SNOPT is the solver Bala used. It is licensed, so it is never committed. The planner uses IPOPT until SNOPT is built; then it switches to SNOPT automatically. To build it, put the SNOPT 7.5 source zip at `~/Downloads/snopt7.zip`, then run:
  ```bash
  bash in_grasp_py/scripts/build_snopt.sh   # installs to ~/.local/opt/snopt7
  ```
  `IN_GRASP_SNOPT_LIB` can point at another build.
- **Bala's Python gait code** (`in_grasp.bala`). It also needs PyKDL and pyOpt, which aren't on PyPI. Build both into `.venv`:
  ```bash
  bash in_grasp_py/scripts/build_pykdl.sh
  bash in_grasp_py/scripts/build_pyopt.sh   # needs SNOPT's source; see the script
  ```
  After this, use `uv sync --inexact`: a plain `uv sync` removes packages it didn't install itself.

## Run

| Command | What it does |
|---|---|
| `uv run in-grasp-demo` | The grasp demo at http://localhost:8090 (Allegro V5). Pick an object (hand-sized YCB objects, Bala's ten first, or a mesh file) and one of its Lightning Grasp grasps, then drag the goal gizmo or press **Random reachable goal**; the planner moves the object from the grasp with the contacts held, and reports each fingertip's drift and gap to the surface. Options: `--object`, `--variant`, `--port`, `--planner-config FILE`, `--grasp-config FILE`, `--print-config` |
| `uv run in-grasp-demo --benchmark` | The benchmark demo: Bala's 100 benchmark goals on his Allegro V4, replanned live as you drag the goal, with his settings (`planner_bala.yaml`). Options: `--goal`, `--variant`, `--planner-config FILE` |
| `uv run in-grasp-grasps --objects benchmark` | Precomputes Lightning Grasp grasps into the demo's cache (`hand-sized`, names, or `--mesh FILE`; `--config FILE`, `--n-contact 4`, `--keep 50`, … , `--force`, `--print-config`) |
| `uv run in-grasp-demo --replay` | Steps through Bala's stored benchmark trajectories |
| `uv run in-grasp-demo --gait` | Plays Bala's recorded finger-gaiting runs, and plans new ones with his gait loop |
| `uv run in-grasp-demo --gait-step` | Finger gaiting, step 1, over the same grasp library: pick a start grasp and drag the final goal; **Find next step** builds the gait graph's edges from the start (library grasps whose pose the start reaches with relaxed rigidity, then a contact switch to their fingers: new finger placed, old finger lifted, clear of the object and in force closure), ranks them by distance to the goal, and plans the best with Bala's planner. Play shows the move and the switch; **Make this the start** continues from there. Options: `--object`, `--port`, `--planner-config FILE`, `--grasp-config FILE` |
| `uv run in-grasp-demo --goal-search` | Goal-pose search over an object's grasp library: every Lightning Grasp grasp with 3 or 4 fingertips, with or without the palm (four grasp sets, cached like the grasp demo's). Drag the goal gizmo; it lists the grasps whose object pose is within k σ of the goal (σ position, σ rotation and k in the GUI) as candidate goal states, and shows each. Ideas for building finger gaiting on it: [FINGER_GAITING_IDEAS.md](FINGER_GAITING_IDEAS.md). Options: `--object`, `--port`, `--grasp-config FILE` |
| `uv run in-grasp-bench --solver snopt` | Reruns Bala's 100-goal benchmark for all five methods and compares with his results (~2.5 min with SNOPT, ~15 min with IPOPT) |
| `uv run pytest` | The test suite (259 tests; one needs the GPU and Lightning Grasp, and one the apple's cached grasp library; they skip without them) |

### Settings (YAML)

The planner's and the grasp generator's settings are YAML files in [in_grasp_py/src/in_grasp/configs/](in_grasp_py/src/in_grasp/configs/), each setting commented:

- **`planner.yaml`** (the grasp demo): method variant, weight preset and overrides, the **finger drift limit**, T, how the solve is seeded, solver, and the contact check and random-goal settings.
- **`planner_bala.yaml`**: Bala's own settings, used by the benchmark demo.
- **`grasps.yaml`**: Lightning Grasp's contacts, batch sizes, friction, filtering (how many grasps to keep, contact error, deduplication) and where it places objects relative to the palm.

Edit those, or keep your own file with only the keys you change and pass it in (`--planner-config`, `--grasp-config`, or `--config` for `in-grasp-grasps`); it is merged over the defaults, and a misspelt key or wrong type is an error naming it. `--print-config` prints the effective settings. The demo's **Save settings** button writes the Planner panel's current values to a file you can pass back. In Python: `PlannerSettings.load(path)` and `GraspSettings.load(path)` from `in_grasp.config`.

**Which goals work.** Bala's methods carry the object rigidly with the thumb tip. Under `rr_const` every other contact fingertip must stay within the **finger drift limit** of its place on the object, and may roll against it by at most 18° about one axis. The default drift limit is 5 mm; Bala's weights allow 44.7 mm, and his benchmark plans drift about 43 mm, which is why fingers could leave the surface. With the contacts held, a grasp moves the object only where the thumb can carry it *and* the other contact fingers can follow within their joint limits: on the V5's grasps, typically 1–2 cm. Each plan starts from the joints that carry the object to the nearest such pose, and the Goal folder says how far that is from the goal. On goals the fingers can follow (what **Random reachable goal** makes; median 15 mm) the planner reaches 88% within 2 mm and 2° with a median drift of 0.6 mm (Bala's settings: 100% reached, but with the fingers drifting 19 mm). For goals out of reach it stops at the nearest held pose ([MIGRATION.md M11](MIGRATION.md)).

From Python:

```python
import numpy as np
from in_grasp import Planner
from in_grasp.config import GraspSettings, PlannerSettings
from in_grasp.grasps import LightningGrasp
from in_grasp.rigid import closest_rigid, finger_drift, rigid_path, roll_limit

lg = LightningGrasp(settings=GraspSettings.load())  # Lightning Grasp in a worker process, with a cache
grasps = lg.generate("assets/ycb/013_apple/google_16k/nontextured.stl")
i = grasps.order("contact_margin")[0]               # the grasp whose contact fingers have the most room
goal = grasps.object_pose[i].copy()
goal[:3, 3] += [0.0, 0.005, 0.0]                    # 5 mm along palm y
s = PlannerSettings.load()                          # planner.yaml: 5 mm drift limit, rigid seed
planner = Planner.from_settings(s)                  # relaxed rigidity on the Allegro V5
req = grasps.request(i, goal, **s.request_kwargs())
near = closest_rigid(planner, req.init_joints, req.object_pose, goal, req.fingers, roll_limit(req.weights[0]))
req.initial_jtraj = rigid_path(planner, req.init_joints, near.q, req.fingers, req.T)  # contacts held all along
res = planner.plan(req, s.solver_options(planner.has_snopt))
res.joint_traj, res.obj_traj, res.feasible          # (11, 16) joints, (11, 4, 4) object poses in palm_link
finger_drift(planner, res.joint_traj, req.fingers)  # each contact fingertip's drift from its place (m)
```

Bala's benchmark runs on his V4: `Planner(hand=ALLEGRO_V4_BALA)` with `Request.from_goal(load_goal_poses()[0])` (`from in_grasp.hand import ALLEGRO_V4_BALA`, `from in_grasp.data import load_goal_poses`).

[in_grasp_py/README.md](in_grasp_py/README.md) is the full guide to the Python 3 code: the planner API, the demos, the benchmark, SNOPT, the gait loop and the C++ build. [MIGRATION.md](MIGRATION.md) has its architecture, findings and decision log.

## Legacy code

Everything outside `in_grasp_py/` is the original ROS 1 Kinetic / Python 2 code. It doesn't build on a modern machine, and it isn't needed to run the code above. `in_grasp_py` compiles a few of its C++ files directly.

| Package | What it is | State |
|---|---|---|
| `in_grasp_manipulation` | The original in-grasp planner (C++ ROS service; older Python planner), benchmark data and scripts | Source of the methods `in_grasp_py` compiles; ROS shell not built |
| `in_hand_manipulation_data` | Data store and error/plot scripts | Data only |
| `grasp_gaits` | ICRA 2018 finger-gaiting / regrasp pipeline | Unbuildable as-is; ported in `in_grasp_py` (M9) |
| `in_hand_manipulation` | Legacy headers and Python 2 controllers | Source of the 2017 gait problems `in_grasp_py` compiles |
| `finger_relocation`, `in_hand_collision_lib`, `grasp_stabilization` | 2019 regrasp refactor | Unfinished; `finger_relocation` doesn't compile |
| `in_hand_controllers`, `in_hand_utils` | BioTac tactile controllers (slip, friction estimation, grasp stabilization), surface normals | Needs the Allegro + BioTac hardware and ROS |
| `in_hand_manipulation_msgs`, `in_hand_manipulation_pipeline` | Messages, an early grasp pipeline | ROS only |
| `old/` | Archived packages | Unused |

[LEGACY.md](LEGACY.md) covers each package in detail, plus dependencies, the original build and run workflows, data formats, branches and gotchas. [docs/ROS_MIGRATION_TODO.md](docs/ROS_MIGRATION_TODO.md) covers the deferred ROS work.

**Branches.** `main` is the default branch and has everything. Bala's older branches (`regrasp_refactor_dev`, `sys_id_dev`, `fcl_dev`, `master`) are kept for history. `sys_id_dev` needs `GIT_LFS_SKIP_SMUDGE=1` to check out ([LEGACY.md §4](LEGACY.md#4-branches-and-history)).
