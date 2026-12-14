"""Headless replication demo for colmpc (ICRA 2025, velocity damper).

For each of the 3 scenes of examples/scenes.yaml, solve the reaching OCP
  (a) without collision constraints (baseline),
  (b) with the distance constraint   (ResidualDistanceCollision, UR 2024),
  (c) with the velocity-damper constraint (ResidualModelVelocityAvoidance, ICRA 2025),
using mim_solvers CSQP (same settings as examples/main_ocp.py), and check the
resulting trajectories with coal distance queries over all collision pairs.
"""

import sys
import time
from pathlib import Path

EX = Path(sys.argv[1] if len(sys.argv) > 1 else "/opt/colmpc/examples")
sys.path.insert(0, str(EX))

import create_ocp  # noqa: E402
import numpy as np  # noqa: E402
import pinocchio as pin  # noqa: E402
from param_parsers import ParamParser  # noqa: E402
from wrapper_panda import PandaWrapper  # noqa: E402

PEN_TOL = -1e-3  # m; tolerance on penetration (distance < 0 means collision)


def min_distance(rmodel, cmodel, xs):
    rdata, cdata = rmodel.createData(), cmodel.createData()
    dmin = np.inf
    for x in xs:
        q = np.array(x[: rmodel.nq])
        pin.computeDistances(rmodel, rdata, cmodel, cdata, q)
        dmin = min(dmin, min(r.min_distance for r in cdata.distanceResults))
    return dmin


def ee_error(rmodel, x, target):
    rdata = rmodel.createData()
    pin.framesForwardKinematics(rmodel, rdata, np.array(x[: rmodel.nq]))
    fid = rmodel.getFrameId("panda2_hand_tcp")
    return np.linalg.norm(rdata.oMf[fid].translation - target.translation)


ok = True
rows = []
for scene in (1, 2, 3):
    rmodel, cmodel, _ = PandaWrapper(capsule=False)()
    pp = ParamParser(EX / "scenes.yaml", scene)
    cmodel = pp.add_collisions(rmodel, cmodel)
    target = pp.get_target_pose()
    X0 = pp.get_X0()
    T = pp.get_T()
    for name in ("none", "distance", "velocity"):
        if name == "none":
            solver, _ = create_ocp.create_ocp_nocol(rmodel, pp)
        elif name == "distance":
            solver, _ = create_ocp.create_ocp_distance(rmodel, cmodel, False, pp)
        else:
            solver, _ = create_ocp.create_ocp_velocity(rmodel, cmodel, pp)
        solver.with_callbacks = False
        xs0 = [X0] * (T + 1)
        us0 = solver.problem.quasiStatic(xs0[:-1])
        t0 = time.time()
        solver.solve(xs0, us0, 100)
        dt = (time.time() - t0) * 1e3
        # copy first: indexing solver.xs[i] directly returns a dangling eigenpy view
        # (first coordinate reads as 0 with crocoddyl 3.2.1 / eigenpy 3.13 wheels)
        X = np.array(solver.xs)
        dmin = min_distance(rmodel, cmodel, X)
        err = ee_error(rmodel, X[-1], target)
        collision_free = dmin >= PEN_TOL
        rows.append((scene, name, solver.iter, dt, dmin, err, collision_free))
        print(
            f"[demo] scene {scene} {name:9s} iters={solver.iter:3d} "
            f"time={dt:8.1f} ms  min_dist={dmin * 100:+7.2f} cm  "
            f"final_ee_err={err * 100:6.2f} cm  "
            f"{'collision-free' if collision_free else 'COLLISION'}",
            flush=True,
        )
        if name != "none" and not collision_free:
            ok = False

n_base_col = sum(1 for r in rows if r[1] == "none" and not r[6])
print(f"[demo] baseline (no constraint) trajectories in collision: {n_base_col}/3")
n_ok = sum(1 for r in rows if r[1] != "none" and r[6])
print(f"[demo] constrained trajectories collision-free: {n_ok}/6")
sys.exit(0 if ok else 1)
