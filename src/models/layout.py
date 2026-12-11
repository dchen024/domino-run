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

# The path: a spiral, winding inward from SPIRAL_R_OUT with SPIRAL_GAP between loops, one
# domino per SPACING along it, each turned to face along the path so it falls onto the next.
# tools/physics_test.py shows chains carry round turns down to 9 cm.
SPACING = 0.6 * DOMINO[2]  # 54 mm between centres, measured along the path
SPIRAL_CENTRE = (0.50, 0.20)
SPIRAL_R_OUT = 0.20
SPIRAL_GAP = 0.11  # between loops: more than a domino's height, so it can't fall onto the next loop in
N = 12


def spiral(n: int = N) -> list[tuple[float, float, float]]:
    """(x, y, yaw degrees) for n dominoes along the spiral, from its outer end inward."""
    cx, cy = SPIRAL_CENTRE
    b = SPIRAL_GAP / (2 * math.pi)
    out, th = [], 0.0
    while len(out) < n:
        r = SPIRAL_R_OUT - b * th
        dx, dy = -r * math.sin(th) - b * math.cos(th), r * math.cos(th) - b * math.sin(th)
        out.append((cx + r * math.cos(th), cy + r * math.sin(th), math.degrees(math.atan2(dy, dx))))
        th += SPACING / math.hypot(dx, dy)
    return out


LINE = spiral()

# The pile: the dominoes start lying flat, scattered in front of the arm (reset jitters and
# turns them, seeded). A fallen run is cleared back into these slots.
PILE = [(x, y) for y in (-0.19, -0.29, -0.39) for x in (0.30, 0.41, 0.52, 0.63)][:N]
PILE_JITTER_M = 0.012
# reset scatters the pile anywhere in this area at random angles (seeded), keeping centres
# PILE_MIN_GAP_M apart so the open gripper fits round each one.
PILE_AREA = (0.25, 0.68, -0.44, -0.15)  # x0, x1, y0, y1
PILE_MIN_GAP_M = 0.10
PILE_MAX_REACH_M = 0.76  # from the arm's base
PILE_STAGING_CLEAR_M = 0.12


def scatter(rng) -> list[tuple[float, float]]:
    """N random pile spots: in PILE_AREA and within reach, PILE_MIN_GAP_M apart, clear of the
    staging spot. Random sequential placement packs loosely, so retry whole scatters until all fit."""
    x0, x1, y0, y1 = PILE_AREA
    best: list[tuple[float, float]] = []
    for _ in range(1000):
        spots: list[tuple[float, float]] = []
        for _ in range(600):
            c = (rng.uniform(x0, x1), rng.uniform(y0, y1))
            if (math.hypot(*c) <= PILE_MAX_REACH_M and math.dist(c, STAGING) >= PILE_STAGING_CLEAR_M
                    and all(math.dist(c, o) >= PILE_MIN_GAP_M for o in spots)):
                spots.append(c)
                if len(spots) == N:
                    return spots
        best = max(best, spots, key=len)
    return best + PILE[len(best):]
FLAT_Z = TABLE_TOP + DOMINO[0] / 2  # a flat domino's centre: it lies on its 90 x 40 face
# Standing a flat domino up happens here, in open table between the pile and the spiral: the
# gripper turns to point along +x, so its body reaches back toward the arm over empty table.
STAGING = (0.62, -0.08)

# A domino is placed well enough when it's this close to its spot, square and upright.
PLACE_TOL_MM, PLACE_TOL_DEG, UPRIGHT_TOL_DEG = 4.0, 5.0, 5.0
FALLEN_DEG = 45.0  # tilted past this, it's down
