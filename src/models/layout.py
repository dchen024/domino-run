"""Domino run layout: one source of truth for the dominoes, the rack and the line.

All lengths in meters, world frame (x away from the arm base, z up). tools/build_scene.py
turns this into the machine config; run_task reads the same numbers.
"""

TABLE_TOP = 0.005  # the table's top face, 5 mm over the floor (as in the viam-labs examples)

# A domino: thin along its local x (the way it falls), wide along y, tall along z.
DOMINO = (0.015, 0.040, 0.090)  # thickness, width, height
MASS = 0.05  # kg
FRICTION = 0.6
COLOR = [0.95, 0.95, 0.92]  # ivory
STAND_Z = TABLE_TOP + DOMINO[2] / 2  # a standing domino's centre
N = 10

# The supply rack: dominoes start standing in two rows, 90 mm apart so the open
# 2F-85 clears a neighbour. reset jitters and turns them (seeded).
RACK = [(x, y) for y in (-0.20, -0.32) for x in (0.30, 0.39, 0.48, 0.57, 0.66)]
RACK_JITTER_M = 0.010
RACK_TURN_DEG = 25.0

# The line: N spots along +x, 0.6 x height apart. tools/physics_test.py shows this spacing
# falls all the way even with the robot's few-mm, few-degree placement errors.
SPACING = 0.6 * DOMINO[2]  # 54 mm
LINE_Y = 0.15
LINE = [(0.25 + i * SPACING, LINE_Y) for i in range(N)]
LINE_YAW = 0.0  # faces across the line, so each one falls onto the next

# A domino is placed well enough when it's this close to its spot, square and upright.
PLACE_TOL_MM, PLACE_TOL_DEG, UPRIGHT_TOL_DEG = 4.0, 5.0, 5.0
FALLEN_DEG = 45.0  # tilted past this, it's down
