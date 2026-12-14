---
venue: ICRA
year: 2025
repo: agimus-project__colmpc
url: https://github.com/agimus-project/colmpc
commit: d342c9d
paper: Collision Avoidance in Model Predictive Control Using Velocity Damper
languages: Python, C++
ros: none
upstream_docker: "Dockerfile broken (base.sh: jrl-cmakemodules master breaks eigenpy 3.9.0, coal built without hpp-fcl compat, mim_solvers devel needs crocoddyl 3; pinned deps too old for HEAD; prebuilt ghcr base-latest stale)"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/ocp_scenes.py
base_image: ubuntu:22.04
gpu_required: "no"
data: bundled
demo: upstream unit tests + reaching OCP on the 3 paper scenes (Panda) without / with distance / with velocity-damper collision constraints, trajectories checked with coal distances
run_command: docker build --progress=plain -f docker/Dockerfile.demo -t osrr/agimus-project__colmpc:demo . && docker run --rm --name osrr_colmpc osrr/agimus-project__colmpc:demo
result: success
result_detail: 6/6 constrained OCPs collision-free (velocity damper margin 8.6/6.0/2.7 cm), 2/3 unconstrained baselines collide; pytest test_collisions 4 passed, test_velocity_avoidance 1 passed 1 skipped; test_integration broken upstream (signature mismatch)
fixes: replaced source-built pinned deps by cmeel/PyPI wheels (crocoddyl 3.2.1, pin 4.1.0, coal 3.0.3, mim-solvers 0.3.0) since HEAD needs crocoddyl>=3 and pinocchio>=3.4; LD_LIBRARY_PATH to cmeel.prefix/lib; copy solver.xs with np.array (dangling eigenpy views); demo treats upstream test_integration TypeError as known upstream bug
image_size: 1.85 GB
build_minutes: 2
work_minutes: 85
date: "2026-12-04"
---

## Summary

colmpc adds collision-avoidance residuals to Crocoddyl: `ResidualDistanceCollision` (UR 2024) and `ResidualModelVelocityAvoidance` (the velocity damper of the ICRA 2025 paper). The upstream Docker files are broken in several ways, and HEAD (v0.4.0) does not build against the dependency versions those files pin anyway. A new `docker/Dockerfile.demo` installs current dependency wheels from PyPI (cmeel), the same route as upstream `docker/pip.sh`, and builds the local checkout. Image build time is about 2 minutes.

The headless demo solves the three paper scenes with the CSQP solver, with no collision constraint, with the distance constraint and with the velocity-damper constraint. All 6 constrained trajectories are collision-free, and 2 of the 3 unconstrained ones penetrate the obstacle. The upstream benchmark shows the velocity damper re-solving warm-started MPC steps in 0-1 iterations (3-5 ms). The distance constraint needs 27-50 iterations (95-400 ms) for the same steps. CPU only.

## Repository

- C++ header-only templates (`include/colmpc/`) plus Boost.Python bindings (`python/`, module `colmpc`), built with CMake and jrl-cmakemodules.
- `examples/`: `main_ocp.py` (meshcat viewer, interactive ENTER loop), `benchmark.py` (headless timing), `create_ocp.py` (OCP builders using `mim_solvers.SolverCSQP`), `scenes.yaml` (3 scenes: ellipsoid obstacles, ellipsoids on the robot, collision pairs), Panda URDF in `examples/models`.
- `tests/`: `test_collisions.py`, `test_velocity_avoidance.py` (finite-difference derivative checks), `test_integration.py`.
- Upstream Docker files: `docker/base.Dockerfile` + `base.sh` (deps from source: jrl-cmakemodules master, eigenpy 3.9.0, coal 3.0.0, pinocchio 3.3.0, example-robot-data 4.1.0, crocoddyl 2.1.0, mim_solvers devel, make -j2), `docker/colmpc.Dockerfile` (FROM ghcr.io/agimus-project/colmpc:base-latest, clones colmpc main), `docker/pip.Dockerfile` (cmeel wheels with old pins). CI uses Nix with current gepetto packages.

## Steps

1. **Prebuilt upstream image.** I pulled `ghcr.io/agimus-project/colmpc:base-latest`. It contains hpp-fcl and pinocchio 3.2.0, with no `coal` Python module. Building `docker/colmpc.Dockerfile` on it fails with `fatal error: coal/collision_data.h: No such file or directory`.
2. **Upstream `docker/base.Dockerfile`.** The build fails at coal's configure step: `Could not find a package configuration file provided by "eigenpy" (requested version 2.9.2)`. eigenpy 3.9.0, configured with the system-installed jrl-cmakemodules master (v2.x, 2026), installs no `eigenpyConfig.cmake`. It is also very slow (`make -j2`).
3. **Patched copy of `base.sh` (later dropped):**
   - Pinning jrl-cmakemodules to v1.1.2 fails: `JRL-CMakemodules require CMake >= 3.22` (the deps declare 3.10).
   - Cloning the deps `--recursive` so each uses its own bundled cmake submodule gets eigenpy and coal to build.
   - pinocchio 3.3.0 then fails: `Could not find ... "hpp-fcl" (requested version 2.1.2)`. Fixed with `COAL_BACKWARD_COMPATIBILITY_WITH_HPP_FCL=ON`, which upstream colmpc.Dockerfile sets but base.sh does not.
   - mim_solvers devel fails: `Could not find a configuration file for package "crocoddyl" ... compatible with requested version "3.0.0"`. Pinned to v0.0.5 as in `colmpc.repos`.
   - mim_solvers v0.0.5 fails with Boost 1.74: `'_1' was not declared in this scope`. Its `callbacks.cpp` does `#define BOOST_BIND_NO_PLACEHOLDERS`; I removed that line with sed. It then needed `ldconfig`.
   - With all deps built (crocoddyl 2.1.0, pinocchio 3.3.0), **colmpc HEAD itself does not compile**: `pinocchio/multibody/coal.hpp: No such file or directory` and `'ActivationModelBase' is not a member of 'crocoddyl'`. HEAD (v0.4.0, "update-gepetto") targets crocoddyl >= 3 and pinocchio >= 3.4, so the pins in README, base.sh and colmpc.repos are out of date for HEAD. That source-build approach takes about 18 minutes per attempt.
4. **Final approach: PyPI/cmeel wheels.**
   - Installed into a venv on ubuntu:22.04: `crocoddyl[build]==3.2.1.1`, `pin[build]==4.1.0`, `mim-solvers[build]==0.3.0`. These pull in coal 3.0.3, eigenpy 3.13.0, cmeel-boost 1.90, numpy 2.2.6 and example-robot-data. Also installed cmake, meshcat, numdifftools, pytest and pyyaml.
   - colmpc builds cleanly with `CMAKE_PREFIX_PATH=$(cmeel cmake)`. The import first failed with `libpinocchio_parsers.so: cannot open shared object file`, fixed with `ENV LD_LIBRARY_PATH=/opt/venv/lib/python3.10/site-packages/cmeel.prefix/lib`. The image builds in about 1.5 minutes.
5. **First demo run.**
   - Collision results were correct.
   - Final end-effector errors looked wrong (91 cm, while the solver's terminal cost said about 12 cm). Cause: indexing `solver.xs[-1]` straight from the binding returns a dangling view whose first coordinate reads 0. `np.array(solver.xs)` gives the correct values, so the demo script now copies first.
   - `tests/test_integration.py` fails with `TypeError: Scene.create_scene() takes from 2 to 3 positional arguments but 4 were given`. This is an upstream test/API mismatch at HEAD: the test calls `create_scene(rmodel, cmodel, test)`, while `tests/scenes.py` defines `create_scene(self, cmodel, scene=1)`. The demo reports it as KNOWN-UPSTREAM-BUG and does not count it.
6. **Second demo run: PASS.** I also ran the upstream `examples/benchmark.py` headless (see Result).

## Result

```
[demo] === 1/2 upstream python unit tests (tests/) ===
4 passed in 0.10s
[demo] test_collisions: PASS
1 passed, 1 skipped, 2 warnings in 0.43s
[demo] test_velocity_avoidance: PASS
1 failed, 1 warning in 0.32s
[demo] test_integration: KNOWN-UPSTREAM-BUG (test/API signature mismatch, not counted)
[demo] === 2/2 OCP scenes 1-3: none vs distance vs velocity-damper constraint ===
[demo] scene 1 none      iters= 39 time=    46.0 ms  min_dist=  -0.66 cm  final_ee_err= 11.86 cm  COLLISION
[demo] scene 1 distance  iters= 42 time=   468.6 ms  min_dist=  +0.00 cm  final_ee_err= 11.86 cm  collision-free
[demo] scene 1 velocity  iters= 45 time=   505.0 ms  min_dist=  +8.57 cm  final_ee_err= 11.84 cm  collision-free
[demo] scene 2 none      iters=  5 time=     6.4 ms  min_dist=  -8.28 cm  final_ee_err=  0.31 cm  COLLISION
[demo] scene 2 distance  iters=  8 time=    73.2 ms  min_dist=  +0.11 cm  final_ee_err=  0.31 cm  collision-free
[demo] scene 2 velocity  iters= 14 time=   103.2 ms  min_dist=  +5.98 cm  final_ee_err=  0.31 cm  collision-free
[demo] scene 3 none      iters= 26 time=    14.7 ms  min_dist=  +2.73 cm  final_ee_err=  2.13 cm  collision-free
[demo] scene 3 distance  iters= 26 time=    17.8 ms  min_dist=  +2.73 cm  final_ee_err=  2.13 cm  collision-free
[demo] scene 3 velocity  iters= 20 time=    19.4 ms  min_dist=  +2.73 cm  final_ee_err=  2.61 cm  collision-free
[demo] baseline (no constraint) trajectories in collision: 2/3
[demo] constrained trajectories collision-free: 6/6
[demo] ocp_scenes: PASS
[demo] RESULT: PASS
```

The distance constraint keeps the gripper exactly on the obstacle surface (0.00 cm in scene 1). The velocity damper keeps a safety margin (8.6 cm and 6.0 cm), which is the qualitative behaviour the paper describes.

Upstream `examples/benchmark.py` (10 warm-started re-solves while the target moves; columns: step, ms, iterations):

```
scene 1 distance: 467/42, 60/8, 41/11, 100/26, 100/27, 94/27, 94/27, 95/28, 95/29, 93/31
scene 1 velocity: 512/45, 181/33, 27/8, 42/14, 3/0, 3/0, 3/0, 3/0, 3/0, 3/0
scene 2 distance: 73/8, 115/15, 222/27, 337/39, 397/50, 394/50, 398/50, 425/50, 379/47, 356/40
scene 2 velocity: 102/14, 6/0, 14/1, 6/0, 5/0, 5/0, 5/0, 5/0, 5/0, 5/0
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/agimus-project__colmpc.git
cd agimus-project__colmpc
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/agimus-project__colmpc:demo .
docker run --rm --name osrr_colmpc osrr/agimus-project__colmpc:demo
# upstream headless benchmark
docker run --rm --name osrr_colmpc osrr/agimus-project__colmpc:demo bash -c 'cd examples && python benchmark.py -s 1 -v'
# interactive meshcat viewer (browser on :7000, press ENTER to step)
docker run --rm -it -p 7000:7000 --name osrr_colmpc osrr/agimus-project__colmpc:demo python examples/main_ocp.py --scene 1
```

## Limitations / notes

- Dependencies are the current 2026 wheels (crocoddyl 3.2.1, pinocchio 4.1.0, coal 3.0.3), not the 2024-era versions pinned in the README and the upstream Docker files. HEAD requires the newer APIs, which matches the repo's Nix CI. The wheel versions are pinned in the Dockerfile.
- I did not reproduce the paper's full quantitative MPC/real-robot experiments (Panda hardware). The demo covers the OCP scenes and the upstream timing benchmark.
- `tests/test_integration.py` is broken upstream at HEAD (signature mismatch); not fixed, because tracked files must not be modified.
- Indexing `solver.xs[i]` directly from Python returns corrupted values with these wheels. Upstream `examples/main_ocp.py` uses `for xs in ocp.xs`; iteration appeared fine in my checks, but direct indexing should be avoided.
- The interactive `main_ocp.py` (meshcat plus an infinite ENTER loop) was not run headless.
- No GPU path; the method is CPU only.
