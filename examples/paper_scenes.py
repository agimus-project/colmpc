"""Reproduce the paper's scenes (ICRA 2025, velocity damper), headless.

For each of the 3 scenes of scenes.yaml, solve the reaching OCP
  (a) without collision constraints (baseline),
  (b) with the distance constraint (ResidualDistanceCollision, UR 2024),
  (c) with the velocity-damper constraint (ResidualModelVelocityAvoidance, ICRA 2025),
with mim_solvers CSQP (the settings of main_ocp.py), and check the trajectories
with coal distance queries over all the collision pairs.
Exits non-zero if a constrained trajectory is in collision (a unit test runs it).
"""

import sys
import time
from pathlib import Path

import create_ocp
import numpy as np
import pinocchio as pin
from param_parsers import ParamParser
from wrapper_panda import PandaWrapper

PEN_TOL = -1e-3  # m; tolerance on penetration (distance < 0 means collision)


def min_distance(rmodel, cmodel, xs):
    rdata, cdata = rmodel.createData(), cmodel.createData()
    dmin = np.inf
    for x in xs:
        pin.computeDistances(rmodel, rdata, cmodel, cdata, x[: rmodel.nq])
        dmin = min(dmin, min(r.min_distance for r in cdata.distanceResults))
    return dmin


def ee_error(rmodel, x, target):
    rdata = rmodel.createData()
    pin.framesForwardKinematics(rmodel, rdata, x[: rmodel.nq])
    fid = rmodel.getFrameId("panda2_hand_tcp")
    return np.linalg.norm(rdata.oMf[fid].translation - target.translation)


ocps = {
    "none": lambda rmodel, cmodel, pp: create_ocp.create_ocp_nocol(rmodel, pp),
    "distance": lambda rmodel, cmodel, pp: create_ocp.create_ocp_distance(
        rmodel, cmodel, False, pp
    ),
    "velocity": create_ocp.create_ocp_velocity,
}

ok = True
for scene in (1, 2, 3):
    rmodel, cmodel, _ = PandaWrapper(capsule=False)()
    pp = ParamParser(Path(__file__).parent / "scenes.yaml", scene)
    cmodel = pp.add_collisions(rmodel, cmodel)
    for name, create in ocps.items():
        solver, _ = create(rmodel, cmodel, pp)
        solver.with_callbacks = False
        xs0 = [pp.get_X0()] * (pp.get_T() + 1)
        t0 = time.time()
        solver.solve(xs0, solver.problem.quasiStatic(xs0[:-1]), 100)
        dt = (time.time() - t0) * 1e3
        # copy: solver.xs[i] is a dangling eigenpy view (crocoddyl 3.2.1, eigenpy 3.13)
        xs = np.array(solver.xs)
        dmin = min_distance(rmodel, cmodel, xs)
        err = ee_error(rmodel, xs[-1], pp.get_target_pose())
        collision_free = dmin >= PEN_TOL
        print(
            f"scene {scene} {name:9s} iters={solver.iter:3d} time={dt:8.1f} ms  "
            f"min_dist={dmin * 100:+7.2f} cm  final_ee_err={err * 100:6.2f} cm  "
            f"{'collision-free' if collision_free else 'COLLISION'}",
            flush=True,
        )
        ok &= collision_free or name == "none"

sys.exit(0 if ok else 1)
