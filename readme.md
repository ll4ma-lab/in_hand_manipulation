# In-Hand Manipulation

Balakumar Sundaralingam's relaxed-rigidity in-grasp manipulation planner and finger-gaiting code for the Allegro hand (LL4MA Lab, University of Utah, 2015–2020), running on Python 3 without ROS, with live [viser](https://viser.studio) demos.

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
```

The first `uv sync` takes about 1.5 minutes. It builds the C++ planner, plus three pinned libraries Ubuntu doesn't provide (IPOPT 3.14, pagmo2 and the SNOPT plugin), into `in_grasp_py/_skbuild/`. Later runs reuse them, and rebuild only when C++ sources change.

### Optional extras

- **Object meshes.** The viewers draw YCB `google_16k` meshes, which aren't in this repo. Point `IN_GRASP_YCB_ROOT` at a copy, for example `export IN_GRASP_YCB_ROOT=~/git_repos/gepetto_project/gepetto_solvers/python/gepetto_solvers/core/objects/ycb/ycb_data/google_16k`. Without them, objects are drawn as axes, and the tests that need them skip.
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
| `uv run in-grasp-demo` | Live planner at http://localhost:8090. Drag the goal gizmo; the hand replans and animates. Options: `--variant`, `--goal`, `--port` |
| `uv run in-grasp-demo --replay` | Steps through Bala's stored benchmark trajectories |
| `uv run in-grasp-demo --gait` | Plays Bala's recorded finger-gaiting runs, and plans new ones with his gait loop |
| `uv run in-grasp-bench --solver snopt` | Reruns Bala's 100-goal benchmark for all five methods and compares with his results (~2.5 min with SNOPT, ~15 min with IPOPT) |
| `uv run pytest` | The test suite (157 tests) |

From Python:

```python
from in_grasp import PRESETS, Planner, Request, plan_two_stage
from in_grasp.data import load_goal_poses

planner = Planner()                                # the relaxed-rigidity method
req = Request.from_goal(load_goal_poses()[0], weights=PRESETS["rr"], T=10)
first, res = plan_two_stage(planner, req)
res.joint_traj, res.obj_traj, res.feasible         # (11, 16) joints, (11, 4, 4) object poses in palm_link
```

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
