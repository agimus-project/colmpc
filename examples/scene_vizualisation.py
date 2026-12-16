# BSD 3-Clause License
#
# Copyright (C) 2024, LAAS-CNRS.
# Copyright note valid unless otherwise stated in individual files.
# All rights reserved.

import os
import sys
from pathlib import Path

from param_parsers import ParamParser
from visualizer import create_viewer
from wrapper_panda import PandaWrapper

# Creating the robot
robot_wrapper = PandaWrapper(capsule=False)
rmodel, cmodel, vmodel = robot_wrapper()

pp = ParamParser(Path(__file__).parent / "scenes.yaml", 3)

cmodel = pp.add_collisions(rmodel, cmodel)
if "COLMPC_NO_VIEWER" in os.environ:  # the unit tests stop before the viewer
    sys.exit()
vis = create_viewer(rmodel, cmodel, cmodel)

vis.display(pp.get_initial_config())
