# COLMPC: Collision Avoidance for MPC

This repo is addon residuals for Crocoddyl for collision avoidance for trajectory optimisation and model predictive control (MPC).
It is composed of two different constraints:
- The first one is **ResidualDistanceCollision**, defined in depths in this [paper](https://gepettoweb.laas.fr/articles/haffemayer2024.html).
Simply, it is the distance between the closest points of the two objects in the collision pair given in input of the residual.
- The second one is **ResidualModelVelocityAvoidance**, defined in depths in this [paper](https://gepettoweb.laas.fr/articles/haffemayer2025.html).
Not only this residual takes the distance between the closest points of the two objects but their approach speed toward each other as well. However, this second residual only works on ellipsoids and spheres for now.

An in-depth comparison is [here](https://gepettoweb.laas.fr/articles/haffemayer2025.html) and a practical comparison is provided here along 3 different scenarios.

## Dependencies

- [Coal](https://github.com/coal-library/coal) >= 3 for collision computations.
- [Pinocchio](https://github.com/stack-of-tasks/pinocchio) >= 4, built with `BUILD_WITH_COLLISION_SUPPORT=ON`, fast rigid body dynamics.
- [Crocoddyl](https://github.com/loco-3d/crocoddyl) >= 3, framework for the solver.
- [eigenpy](https://github.com/stack-of-tasks/eigenpy) >= 3 for the Python bindings.
- For the examples: [MiM Solvers](https://github.com/machines-in-motion/mim_solvers) (SQP and constrained SQP solvers) and [Meshcat](https://github.com/meshcat-dev/meshcat-python) for visualization.

The versions tested by the CI are pinned in [flake.lock](flake.lock) (Nix).

## Installation

### Nix (tested by the CI)

Install [Nix](https://nixos.org/download/) with flakes enabled, then from a clone of this repository:

```bash
nix build    # colmpc and its Python bindings
nix develop  # a shell with the dependencies, to build with CMake
nix run . -- examples/paper_scenes.py  # a Python with colmpc and the examples' dependencies
```

Every example runs this way: `nix run . -- examples/<example>.py [args]`. They all run as unit tests too (up to their viewer or GUI, with `COLMPC_NO_VIEWER=1`), so the CI checks them on every pull request.

The binaries come from the [gepetto cachix](https://gepetto.cachix.org) cache, so nothing heavy is compiled locally.

### From source

Install the dependencies above (from your package manager, the PyPI wheels, or their sources in the order coal, pinocchio, crocoddyl, mim_solvers), then:

```bash
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=<prefix>
cmake --build build
cmake --build build -t install
```

There is no tested script for a full build from source: Nix is the tested route.

## Reproducing the paper

[examples/paper_scenes.py](examples/paper_scenes.py) solves the reaching OCP of the 3 scenes of [examples/scenes.yaml](examples/scenes.yaml) with mim_solvers CSQP, three times each: without collision constraints, with the distance constraint (`ResidualDistanceCollision`, UR 2024) and with the velocity damper (`ResidualModelVelocityAvoidance`, ICRA 2025). It checks every trajectory with coal distance queries over all the collision pairs, and exits non-zero if a constrained trajectory is in collision. It runs as a unit test, so the CI checks it on every pull request.

```bash
git clone https://github.com/agimus-project/colmpc && cd colmpc
nix run . -- examples/paper_scenes.py
```

Expected output (the times depend on the machine):

```
scene 1 none      iters= 39 time=    38.3 ms  min_dist=  -0.66 cm  final_ee_err= 11.86 cm  COLLISION
scene 1 distance  iters= 42 time=   352.7 ms  min_dist=  +0.00 cm  final_ee_err= 11.86 cm  collision-free
scene 1 velocity  iters= 45 time=   380.0 ms  min_dist=  +8.57 cm  final_ee_err= 11.84 cm  collision-free
scene 2 none      iters=  5 time=     5.2 ms  min_dist=  -8.28 cm  final_ee_err=  0.31 cm  COLLISION
scene 2 distance  iters=  8 time=    55.1 ms  min_dist=  +0.11 cm  final_ee_err=  0.31 cm  collision-free
scene 2 velocity  iters= 14 time=    79.9 ms  min_dist=  +5.98 cm  final_ee_err=  0.31 cm  collision-free
scene 3 none      iters= 26 time=    12.6 ms  min_dist=  +2.73 cm  final_ee_err=  2.13 cm  collision-free
scene 3 distance  iters= 26 time=    15.5 ms  min_dist=  +2.73 cm  final_ee_err=  2.13 cm  collision-free
scene 3 velocity  iters= 20 time=    16.4 ms  min_dist=  +2.73 cm  final_ee_err=  2.61 cm  collision-free
```

Without constraints the arm goes through the obstacle in scenes 1 and 2. The distance constraint keeps the gripper on the obstacle surface (0.00 cm in scene 1), while the velocity damper keeps a safety margin (8.6 cm and 6.0 cm), the behaviour the paper describes.

[examples/benchmark.py](examples/benchmark.py) times 10 warm-started re-solves while the target moves (columns: step, ms, iterations). After the first steps, the velocity damper re-solves in 0 or 1 iteration (3 to 5 ms), against 27 to 50 iterations (95 to 400 ms) with the distance constraint:

```bash
nix run . -- examples/benchmark.py --scene 1 --velocity
nix run . -- examples/benchmark.py --scene 1
```

[examples/main_ocp.py](examples/main_ocp.py) shows a scene in the meshcat viewer (open the printed URL in a browser, press ENTER to step):

```bash
nix run . -- examples/main_ocp.py --scene 1
nix run . -- examples/main_ocp_interactive.py --scene 1  # with a Tk window to edit the obstacle
```

These scenes reproduce the paper's OCP comparison; the MPC and real-robot (Panda) experiments are not part of this repository's tests.

As the code is still in developpement, the code is constantly moving and sometimes, examples do not work. Hence, do not hesitate to contact me at [ahaffemaye@laas.fr](mailto:ahaffemaye@laas.fr).

# Citation
To cite **COLMPC** in your academic research, please use the following bibtex entry:
```bibtex
@inproceedings{haffemayer_model_2024,
	title = {Model predictive control under hard collision avoidance constraints for a robotic arm},
	author = {Haffemayer, Arthur and Jordana, Armand and Fourmy, Médéric and Wojciechowski, Krzysztof and Saurel, Guilhem and Petrík, Vladimír and Lamiraux, Florent and Mansard, Nicolas},
    booktitle={Ubiquitous Robots (UR)}
	year = {2024},
}

@unpublished{haffemayer:hal-04707324,
  TITLE = {{Collision Avoidance in Model Predictive Control using Velocity Damper}},
  AUTHOR = {Haffemayer, Arthur and Jordana, Armand and de Matte{\"i}s, Ludovic and Wojciechowski, Krzysztof and Lamiraux, Florent and Mansard, Nicolas},
  URL = {https://laas.hal.science/hal-04707324},
  NOTE = {working paper or preprint},
  YEAR = {2024},
  MONTH = Sep,
  PDF = {https://laas.hal.science/hal-04707324v1/file/ICRA_2025__1_-11.pdf},
  HAL_ID = {hal-04707324},
  HAL_VERSION = {v1},
}
```
