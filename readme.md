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
| `uv run in-grasp-demo` | The grasp demo at http://localhost:8090 (Allegro V5). Pick an object (hand-sized YCB objects, Bala's ten first, or a mesh file) and one of its Lightning Grasp grasps, then drag the goal gizmo or press **Random reachable goal**; the planner moves the object from the grasp and reports how far each fingertip drifts from the surface. Options: `--object`, `--variant`, `--port` |
| `uv run in-grasp-demo --benchmark` | The benchmark demo: Bala's 100 benchmark goals on his Allegro V4, replanned live as you drag the goal. Options: `--goal`, `--variant` |
| `uv run in-grasp-grasps --objects benchmark` | Precomputes Lightning Grasp grasps into the demo's cache (`hand-sized`, names, or `--mesh FILE`; `--n-contact 4`, `--force`) |
| `uv run in-grasp-demo --replay` | Steps through Bala's stored benchmark trajectories |
| `uv run in-grasp-demo --gait` | Plays Bala's recorded finger-gaiting runs, and plans new ones with his gait loop |
| `uv run in-grasp-bench --solver snopt` | Reruns Bala's 100-goal benchmark for all five methods and compares with his results (~2.5 min with SNOPT, ~15 min with IPOPT) |
| `uv run pytest` | The test suite (190 tests; one needs the GPU and Lightning Grasp, and skips without them) |

**Which goals work.** Bala's methods carry the object rigidly with the thumb tip, so a grasp reaches exactly only the poses its four thumb joints can produce. On such goals (what **Random reachable goal** makes) the planner gets within 2 mm and 2° about 95% of the time; a freely dragged goal usually isn't one, and the plan is the closest compromise the method finds ([MIGRATION.md M11](MIGRATION.md)).

From Python:

```python
import numpy as np
from in_grasp import Planner, plan_two_stage
from in_grasp.grasps import LightningGrasp

lg = LightningGrasp()                              # Lightning Grasp in a worker process, with a cache
grasps = lg.generate(".../013_apple/google_16k/nontextured.stl")
i = grasps.order("epsilon")[0]                     # the best grasp by the Ferrari-Canny metric
goal = grasps.object_pose[i].copy()
goal[:3, 3] += [0.0, 0.005, 0.0]                   # 5 mm along palm y
planner = Planner()                                # relaxed rigidity on the Allegro V5
first, res = plan_two_stage(planner, grasps.request(i, goal))
res.joint_traj, res.obj_traj, res.feasible         # (11, 16) joints, (11, 4, 4) object poses in palm_link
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
