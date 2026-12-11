"""Does the domino run's line fall all the way? Plain MuJoCo, from src/models/layout.py.

    uv run --with mujoco --with numpy python tools/physics_test.py

Stands N dominoes in a line on the table (MuJoCo settings as the viam-labs:mujoco-sim module
uses with a 2F-85: elliptic friction cones, impratio 10), tips the first one, and reports how
many fell, for a few spacings and for random placement errors like the robot's.
"""

import math
import sys

import mujoco
import numpy as np
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src" / "models"))
import layout as L  # noqa: E402

TABLE_TOP = L.TABLE_TOP


def xml(n, size, spacing, friction, mass, errs, rng):
    h, w, t = size  # height, width, thickness
    bodies = ""
    for i in range(n):
        dx, dy, dyaw = (rng.normal(0, errs[0]), rng.normal(0, errs[0]), rng.normal(0, errs[1])) if errs else (0, 0, 0)
        bodies += (f'<body name="d{i}" pos="{0.30 + i * spacing + dx} {dy} {TABLE_TOP + h / 2 + 0.0005}" euler="0 0 {math.degrees(dyaw)}">'
                   f'<freejoint/><geom type="box" size="{t / 2} {w / 2} {h / 2}" mass="{mass}" friction="{friction} 0.005 0.0001"/></body>')
    return f"""
<mujoco>
  <option timestep="0.002" cone="elliptic" impratio="10"/>
  <worldbody>
    <geom type="plane" size="3 3 0.1"/>
    <geom type="box" pos="0.5 0 {TABLE_TOP - 0.01}" size="0.9 0.65 0.01" friction="1.0 0.005 0.0001"/>
    {bodies}
  </worldbody>
</mujoco>"""


def run(n, size, spacing, friction=0.6, mass=0.05, errs=None, seed=0) -> tuple[int, float, int]:
    rng = np.random.default_rng(seed)
    m = mujoco.MjModel.from_xml_string(xml(n, size, spacing, friction, mass, errs, rng))
    d = mujoco.MjData(m)
    mujoco.mj_step(m, d, nstep=250)  # settle: does any fall on its own?
    early = sum(tilt(d, m, i) > 20 for i in range(n))
    # the push: tip the first domino toward the line, like the gripper nudging its top
    j = m.body("d0").jntadr[0]
    w0 = 3.0  # rad/s, pivoting on its bottom edge: the centre moves forward at w0 * h / 2 too
    d.qvel[m.jnt_dofadr[j] + 0] = w0 * size[0] / 2
    d.qvel[m.jnt_dofadr[j] + 4] = w0  # about y: its top swings toward +x, down the line
    t_last = None
    for step in range(int(4.0 / m.opt.timestep)):
        mujoco.mj_step(m, d)
        if t_last is None and tilt(d, m, n - 1) > 60:
            t_last = d.time
    fell = sum(tilt(d, m, i) > 45 for i in range(n))
    return fell, t_last or float("nan"), early


def tilt(d, m, i) -> float:
    a = m.jnt_qposadr[m.body(f"d{i}").jntadr[0]]
    w, x, y, z = d.qpos[a + 3:a + 7]
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def run_path(points, errs, seed):
    """Dominoes at (x, y, yaw deg) along the layout's path; push the first along its facing."""
    rng = np.random.default_rng(seed)
    t, w, h = L.DOMINO
    b = ""
    for i, (x, y, yaw) in enumerate(points):
        dx, dy, dyaw = (rng.normal(0, errs[0]), rng.normal(0, errs[0]), rng.normal(0, errs[1])) if errs else (0, 0, 0)
        b += (f'<body name="d{i}" pos="{x + dx} {y + dy} {TABLE_TOP + h / 2 + 0.0005}" euler="0 0 {yaw + math.degrees(dyaw)}">'
              f'<freejoint/><geom type="box" size="{t / 2} {w / 2} {h / 2}" mass="{L.MASS}" friction="{L.FRICTION} 0.005 0.0001"/></body>')
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><option timestep="0.002" cone="elliptic" impratio="10"/><worldbody>
      <geom type="plane" size="3 3 0.1"/><geom type="box" pos="0.5 0 {TABLE_TOP - 0.01}" size="0.9 0.9 0.01" friction="1 0.005 0.0001"/>{b}</worldbody></mujoco>""")
    d = mujoco.MjData(m)
    mujoco.mj_step(m, d, nstep=250)
    early = sum(tilt(d, m, i) > 20 for i in range(len(points)))
    j = m.body("d0").jntadr[0]
    dof, a, w0 = m.jnt_dofadr[j], math.radians(points[0][2]), 3.0
    d.qvel[dof:dof + 3] = [w0 * h / 2 * math.cos(a), w0 * h / 2 * math.sin(a), 0]
    d.qvel[dof + 3:dof + 6] = [0, w0, 0]  # a free joint's spin is in the body's own frame: about its y, top toward its facing
    mujoco.mj_step(m, d, nstep=int(5.0 / m.opt.timestep))
    return sum(tilt(d, m, i) > 45 for i in range(len(points))), early


def main() -> None:
    n = L.N
    print(f"layout: {n} dominoes {L.DOMINO[2] * 1000:.0f} x {L.DOMINO[1] * 1000:.0f} x {L.DOMINO[0] * 1000:.0f} mm, "
          f"{L.SPACING * 1000:.0f} mm apart along a spiral from {L.SPIRAL_R_OUT * 100:.0f} cm in, {L.SPIRAL_GAP * 100:.0f} cm between loops")
    fell, early = run_path(L.LINE, None, 0)
    print(f"  placed exactly: {fell}/{n} fell, {early} fell on their own")
    for errs, label in (((0.002, math.radians(2)), "2 mm / 2 deg"), ((0.004, math.radians(5)), "4 mm / 5 deg (the pass tolerance)")):
        res = [run_path(L.LINE, errs, s) for s in range(10)]
        print(f"  {label} placement noise: {sum(r[0] == n for r in res)}/10 runs all fell {[r[0] for r in res]}, {sum(r[1] for r in res)} early falls")
    # a domino let go 2 mm over the table (as run_task does) lands standing
    size = (L.DOMINO[2], L.DOMINO[1], L.DOMINO[0])
    m = mujoco.MjModel.from_xml_string(xml(1, size, L.SPACING, L.FRICTION, L.MASS, None, np.random.default_rng(0)).replace(
        f"{TABLE_TOP + size[0] / 2 + 0.0005}", f"{TABLE_TOP + size[0] / 2 + 0.002}"))
    d = mujoco.MjData(m)
    mujoco.mj_step(m, d, nstep=1000)
    print(f"  released 2 mm up: tilt {tilt(d, m, 0):.1f} deg after 2 s")


if __name__ == "__main__":
    main()
