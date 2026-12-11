"""Domino run layout: one source of truth for the dominoes, the rack and the line.

All lengths in meters, world frame (x away from the arm base, z up). tools/build_scene.py
turns this into the machine config; run_task reads the same numbers.
"""

import math

TABLE_TOP = 0.005  # the table's top face, 5 mm over the floor (as in the viam-labs examples)

# A domino: thin along its local x (the way it falls), wide along y, tall along z.
DOMINO = (0.015, 0.040, 0.090)  # thickness, width, height
MASS = 0.05  # kg
FRICTION = 0.6
COLOR = [0.95, 0.95, 0.92]  # ivory; cameras see each domino's face texture instead (tools/make_textures.py)
TEXTURE_SEED = 7  # which pips each domino gets
STAND_Z = TABLE_TOP + DOMINO[2] / 2  # a standing domino's centre

# The path: an S across the table, one domino per SPACING along it, each turned to face along
# the path so it falls onto the next. A straight lead-in, a 90 degree right turn and a 90 degree
# left turn of radius TURN_R. tools/physics_test.py shows chains carry round turns down to 15 cm.
SPACING = 0.6 * DOMINO[2]  # 54 mm between centres, measured along the path
TURN_R = 0.22
LEAD_IN = 0.10
PATH_START = (0.20, 0.35)  # heading +x


def path_point(s_m: float) -> tuple[float, float, float]:
    """(x, y, yaw in degrees) at distance s along the S."""
    x0, y0 = PATH_START
    if s_m <= LEAD_IN:
        return x0 + s_m, y0, 0.0
    s_m -= LEAD_IN
    x0 += LEAD_IN
    arc = math.pi / 2 * TURN_R
    if s_m <= arc:  # right turn: centre below, heading turns from +x to -y
        a = s_m / TURN_R
        return x0 + TURN_R * math.sin(a), y0 - TURN_R * (1 - math.cos(a)), -math.degrees(a)
    s_m -= arc
    x1, y1 = x0 + TURN_R, y0 - TURN_R  # heading -y; left turn: centre to the +x side
    a = min(s_m / TURN_R, math.pi / 2)
    return x1 + TURN_R * (1 - math.cos(a)), y1 - TURN_R * math.sin(a), -90.0 + math.degrees(a)


PATH_LEN = LEAD_IN + math.pi * TURN_R  # the lead-in and two quarter circles
N = int(PATH_LEN // SPACING) + 1  # 15
LINE = [path_point(i * SPACING) for i in range(N)]  # (x, y, yaw)

# The supply rack: dominoes start standing in three rows, 90 mm apart so the open
# 2F-85 clears a neighbour. reset jitters and turns them (seeded).
RACK = [(x, y) for y in (-0.20, -0.30, -0.40) for x in (0.28, 0.37, 0.46, 0.55, 0.64)][:N]
RACK_JITTER_M = 0.010
RACK_TURN_DEG = 25.0

# A domino is placed well enough when it's this close to its spot, square and upright.
PLACE_TOL_MM, PLACE_TOL_DEG, UPRIGHT_TOL_DEG = 4.0, 5.0, 5.0
FALLEN_DEG = 45.0  # tilted past this, it's down
