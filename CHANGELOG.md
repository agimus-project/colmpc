# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Fixed

- `test_velocity_avoidance` no longer fails about one run in fifty: its Python reference uses coal's default distance request, as `ResidualModelVelocityAvoidance` does (with a 1e-9 GJK tolerance it differed by up to 0.013 when the ellipsoids nearly touch), and pinocchio's random configurations are seeded ([#221](https://github.com/agimus-project/colmpc/pull/221)).

## [1.1.0] - 2026-12-16

### Changed

- Docker removed (`docker/` and its workflow; `ghcr.io/agimus-project/colmpc:base-*` is no longer published): the source build no longer worked (pinocchio 3.3 and crocoddyl 2.1 are too old, and jrl-cmakemodules master breaks eigenpy 3.9.0). Nix is the tested route; the README documents it, the dependencies and the source build ([#218](https://github.com/agimus-project/colmpc/pull/218)).

### Added

- `examples/paper_scenes.py` reproduces the paper's scenes (no constraint, distance, velocity damper) and checks the trajectories with coal; it runs as a unit test. Every example now runs as a unit test, up to its viewer or GUI (`COLMPC_NO_VIEWER=1`); `--scene` defaults to 1, and `param_parsers.py` and `scene_vizualisation.py` find `scenes.yaml` from any directory, and `PandaWrapper(capsule=True)` works with pinocchio 4. The `nix run` Python has meshcat, mim-solvers, pyyaml and tkinter, so every example runs with `nix run . -- examples/<example>.py` ([#218](https://github.com/agimus-project/colmpc/pull/218)).

## [1.0.0] - 2026-12-16

### Changed

- **Breaking**: require pinocchio 4: the headers use `pinocchio/multibody/coal.hpp` and `toCoalTransform3s` ([#176](https://github.com/agimus-project/colmpc/pull/176), [#177](https://github.com/agimus-project/colmpc/pull/177)).
- The last hpp-fcl names replaced by coal, and coal declared in `package.xml` ([#175](https://github.com/agimus-project/colmpc/pull/175)).
- jrl-cmakemodules is no longer a git submodule: it is found on the system, or fetched ([#187](https://github.com/agimus-project/colmpc/pull/187)).
- Nix: flake overlay, Python bindings, gepetto/nix template ([#121](https://github.com/agimus-project/colmpc/pull/121), [#145](https://github.com/agimus-project/colmpc/pull/145), [#165](https://github.com/agimus-project/colmpc/pull/165), [#166](https://github.com/agimus-project/colmpc/pull/166)).

### Added

- Install the headers of `StateMultibody`, free-fwddyn and `ResidualDistanceCollision2`, so that C++ projects can use them ([#209](https://github.com/agimus-project/colmpc/pull/209)).
- Dockerfile and scripts to run the tests and the paper's scenes, with an independent replication log ([#213](https://github.com/agimus-project/colmpc/pull/213)).

### Fixed

- `libcolmpc` now contains the explicit instantiations of `StateMultibody` and of the free-fwd model and data: a C++ program linking only `colmpc::colmpc` had undefined references ([#210](https://github.com/agimus-project/colmpc/pull/210)).
- The free-fwd data no longer segfaults on a model without constraints ([#210](https://github.com/agimus-project/colmpc/pull/210)).
- Include guard in `data/geometry-data.hpp` ([#209](https://github.com/agimus-project/colmpc/pull/209)).
- Missing include of the pinocchio/coal conversions ([#162](https://github.com/agimus-project/colmpc/pull/162)).

## [0.4.0] - 2025-10-23

### Added

- CMake option `BUILD_STANDALONE_PYTHON_INTERFACE`.

### Fixed

- Explicit template instantiation with crocoddyl 3.1.0 ([#117](https://github.com/agimus-project/colmpc/pull/117)).

## [0.3.0] - 2025-09-12

### Added

- `ActivationModelQuadExp`, and distances computed with coal's `ComputeDistance`, which is faster ([#38](https://github.com/agimus-project/colmpc/pull/38)).
- More activations for collision avoidance: the generalized exponential `exp(-(d/d0)^N)` (N = 1 and 2) and the quadratic max `max(1 - d/d0, 0)^2` ([#53](https://github.com/agimus-project/colmpc/pull/53)).
- Distances computed once per node: `StateMultibody` (a state that holds a geometry model), a free-fwd dynamics model that computes the distances of the active pairs, and `ResidualDistanceCollision2`, which reads them ([#76](https://github.com/agimus-project/colmpc/pull/76)).
- Nix packaging and CI ([#36](https://github.com/agimus-project/colmpc/pull/36), [#52](https://github.com/agimus-project/colmpc/pull/52), [#54](https://github.com/agimus-project/colmpc/pull/54), [#64](https://github.com/agimus-project/colmpc/pull/64), [#84](https://github.com/agimus-project/colmpc/pull/84)).

### Changed

- **Breaking**: `std::shared_ptr` instead of `boost::shared_ptr`, as crocoddyl 3 ([#39](https://github.com/agimus-project/colmpc/pull/39)).
- hpp-fcl replaced by coal ([#37](https://github.com/agimus-project/colmpc/pull/37), [#43](https://github.com/agimus-project/colmpc/pull/43)).
- CMake 3.22 or newer; `package.xml` is installed by jrl-cmakemodules.

### Fixed

- `cwiseMax` instead of `max` on Eigen arrays ([#75](https://github.com/agimus-project/colmpc/pull/75)).

## [0.2.0] - 2024-10-04

The code of the ICRA 2025 paper, with examples that compare the velocity damper constraint to the distance constraint.

### Added

- `ResidualModelVelocityAvoidance`, the velocity damper ([#26](https://github.com/agimus-project/colmpc/pull/26)).
- Python bindings of `ResidualDataDistanceCollision`, and a getter and setter of the collision pair id ([#12](https://github.com/agimus-project/colmpc/pull/12)).
- Examples of the paper, with a meshcat server ([#28](https://github.com/agimus-project/colmpc/pull/28), [#30](https://github.com/agimus-project/colmpc/pull/30)).
- Installation from source or pip, optionally in docker, a `.repos` file, and GitHub Actions that build the docker images ([#6](https://github.com/agimus-project/colmpc/pull/6), [#7](https://github.com/agimus-project/colmpc/pull/7), [#8](https://github.com/agimus-project/colmpc/pull/8), [#29](https://github.com/agimus-project/colmpc/pull/29)).
- Unit and integration tests ([#10](https://github.com/agimus-project/colmpc/pull/10), [#14](https://github.com/agimus-project/colmpc/pull/14), [#15](https://github.com/agimus-project/colmpc/pull/15)).
- Citation and license headers ([#11](https://github.com/agimus-project/colmpc/pull/11), [#31](https://github.com/agimus-project/colmpc/pull/31)).

### Changed

- Simpler distance residual ([#23](https://github.com/agimus-project/colmpc/pull/23)).
- OpenMP declared as a CMake dependency ([#17](https://github.com/agimus-project/colmpc/pull/17)).
- The examples no longer need mim_robots ([#5](https://github.com/agimus-project/colmpc/pull/5)).

### Fixed

- pinocchio 2.7 syntax and `parentJoint` ([#4](https://github.com/agimus-project/colmpc/pull/4)).
- The hpp-fcl result is cleared before each distance computation, so that the exposed closest point `cp1` is no longer zero ([#13](https://github.com/agimus-project/colmpc/pull/13)).
- URDF paths of the examples ([#22](https://github.com/agimus-project/colmpc/pull/22)).

## [0.1.0] - 2024-02-01

First release.

### Added

- `ResidualDistanceCollision`: the distance between two objects of a pinocchio geometry model, computed by hpp-fcl, as a crocoddyl residual, with its Python bindings.
- Examples: an MPC that reaches targets around obstacles, the scenes and their analysis.

[Unreleased]: https://github.com/agimus-project/colmpc/compare/v1.1.0...HEAD
[1.1.0]: https://github.com/agimus-project/colmpc/compare/v1.0.0...v1.1.0
[1.0.0]: https://github.com/agimus-project/colmpc/compare/v0.4.0...v1.0.0
[0.4.0]: https://github.com/agimus-project/colmpc/compare/v0.3.0...v0.4.0
[0.3.0]: https://github.com/agimus-project/colmpc/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/agimus-project/colmpc/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/agimus-project/colmpc/releases/tag/v0.1.0
