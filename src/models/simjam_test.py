"""The simjam-test service for the domino run.

A UR5e with a Robotiq 2F-85 builds a domino spiral and knocks it down, twice. The dominoes
start lying flat in a pile. For each one the robot grips it flat, stands it up at a staging
spot (lift, turn the wrist so the gripped end points +x, point the gripper sideways so that
end swings up, set it down), then picks it upright and places it on the spiral, 54 mm apart
along the path and turned to face along it. Then it pushes the first one over. For the second
cycle it clears the fallen chain back into the pile, from the end of the chain backward, and
builds again: in the order they fell (the first one knocked over lies on top), each is laid
flat on the orange staging spot, stood up there and placed back on its spot. A run passes
when every cycle places every domino with none falling early, and then they all fall.

    {"command": "reset"}                  -> dominoes lying flat in the pile, jittered and turned (seedable)
    {"command": "reset", "seed": 7}       -> the same pile as any other reset with seed 7
    {"command": "run"}                    -> one round: build from the pile, knock it down: {"passed", "summary", "metrics"}
    {"command": "run", "cycles": 2}       -> then put the fallen dominoes back and knock them down again
    {"command": "run", "push": false}     -> build once and stop, to look before it falls
    {"command": "stand", "domino": "domino-3"} -> stand one flat domino up at the staging spot (to test)
    {"command": "reset", "knocked": true} -> start from a knocked-down spiral instead (to test round two):
                                            the next run's first round is the rebuild
    {"command": "push"}                   -> push the first domino of what's standing
    {"command": "status"}                 -> the last run's result

Positions come from the world's get_prop_pose (the sim's ground truth).
"""

import asyncio
import math
import random
import time
from typing import ClassVar, Mapping, Optional, Sequence, Tuple

from typing_extensions import Self
from viam.components.arm import Arm
from viam.components.generic import Generic as GenericComponent
from viam.components.gripper import Gripper
from viam.logging import getLogger
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import GeometriesInFrame, Geometry, Pose, PoseInFrame, RectangularPrism, ResourceName, Transform, Vector3, WorldState
from viam.proto.service.motion import CollisionSpecification, Constraints, LinearConstraint
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.services.generic import Generic
from viam.services.motion import Motion
from viam.utils import ValueTypes, struct_to_dict

from models import layout as L

LOGGER = getLogger(__name__)

MOTION = "rdk:service:motion/builtin"
DOMINOES = [f"domino-{i}" for i in range(L.N)]
CARRY_MM = 200  # over the standing dominoes (95 mm tall) with one hanging under the fingers
APPROACH_MM = 35
LIFT_MM = 45  # after letting go, rise straight up this far
# The 2F-85's frame (155.8 mm off the flange) sits 4.5 mm above its open fingertips, and they
# reach up to 13 mm lower as they close: grip with the frame this far under a domino's top.
GRIP_BELOW_TOP_MM = 8
RELEASE_GAP_MM = 2  # let go with the domino's bottom this far over the table
SETTLE_MM = 20  # come down to this far over the release height, then ease the last bit
SETTLE_S = 0.5  # after opening, let the domino settle before the fingers move away
STANDING_BERTH_M = 0.020  # the planner keeps this clear of every standing domino
NEAR_STAGING_M = 0.12  # a domino lying this close to the orange spot blocks it: fix it first
ON_STAGING_M = 0.03
LIFTED_M = 0.04
ALIGN_MM, ALIGN_DEG, ALIGN_STEPS = 2.0, 2.0, 3  # the chain carries through 4 mm / 5 deg errors
MAX_TRIES = 3  # per domino: place, then re-pick and re-place one that's off its spot
PUSH_HEIGHT_MM = 70  # push the first domino here, well over its centre of mass
PUSH_FINGERTIP_DROP_MM = 17.7  # closed fingertips sit this far under the frame
CHAIN_WAIT_S = 4.0
LINE_TOL_MM, LINE_ORIENT_TOL_DEG = 40, 30
# Gripping a flat domino (15 mm thick): the frame this high over the table puts the open
# fingertips ~4.5 mm lower and the closing ones lower still, on its 15 mm edges.
FLAT_GRIP_MM = (19, 16)  # try the first, then the second if it didn't lift
STAND_LIFT_MM = 160
STAND_OFFSET_M = 0.025  # grip this far toward the end that swings up, so the grip ends up high
STAND_DROP_MM = 3  # let go with the standing domino's bottom this far over the table
PAD_BEHIND_TIP_M = 0.010  # pointing sideways, what the pads hold sits this far behind the frame
STAND_TRIES = 2
CLEAR_DROP_MM = 4
MAX_RECOVERIES = 4  # per build: dominoes knocked over by accident and put back


def yaw_of(q: Sequence[float]) -> float:
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def tilt_of(q: Sequence[float]) -> float:
    _, x, y, _ = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def quat_z(deg: float) -> list[float]:
    h = math.radians(deg) / 2
    return [math.cos(h), 0.0, 0.0, math.sin(h)]


def rot(q: Sequence[float]) -> list[list[float]]:
    w, x, y, z = q
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def lie(q: Sequence[float]) -> str:
    """'upright', 'flat' (on its 90 x 40 face), 'side' (on a 90 x 15 edge) or 'leaning'."""
    r = rot(q)
    c = math.cos(math.radians(15))
    if abs(r[2][2]) > c:
        return "upright"
    if abs(r[2][0]) > c:
        return "flat"
    if abs(r[2][1]) > c:
        return "side"
    return "leaning"


def heading(r: list[list[float]], axis: int) -> float:
    """The world heading (deg) of a body axis projected on the table."""
    return math.degrees(math.atan2(r[1][axis], r[0][axis]))


def half_turn(deg: float) -> float:
    """An angle folded into (-90, 90]: a domino looks the same turned 180 degrees."""
    d = deg % 180
    return d - 180 if d > 90 else d


class SimJamTest(Generic, EasyResource):
    # scripts/rename.py rewrites the middle part to your module's name.
    MODEL: ClassVar[Model] = Model(ModelFamily("hackathons", "domino-run"), "simjam-test")

    world: GenericComponent
    arm: Arm
    gripper: Gripper
    gripper_name: str
    motion: Motion
    last_result: Optional[dict] = None
    knocked_order: Optional[list] = None  # set by reset {"knocked": true}: the next run starts with the rebuild

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        resource = super().new(config, dependencies)
        resource.reconfigure(config, dependencies)
        return resource

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        a = struct_to_dict(config.attributes)
        return [str(a.get("world", "sim-world")), str(a.get("arm", "pick-arm")), str(a.get("gripper", "pick-gripper")), MOTION], []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> None:
        a = struct_to_dict(config.attributes)
        self.world = dependencies[GenericComponent.get_resource_name(str(a.get("world", "sim-world")))]
        self.arm = dependencies[Arm.get_resource_name(str(a.get("arm", "pick-arm")))]
        self.gripper_name = str(a.get("gripper", "pick-gripper"))
        self.gripper = dependencies[Gripper.get_resource_name(self.gripper_name)]
        self.motion = dependencies[Motion.get_resource_name("builtin")]

    # ---- the sim ----

    async def pose(self, name: str) -> dict:
        p = (await self.world.do_command({"command": "get_prop_pose", "prop": name}))["pose"]
        q = p["orientation_wxyz"]
        t = tilt_of(q)
        # tilt from upright either way up: a domino standing on its head is just as upright
        return {"x": p["position"][0], "y": p["position"][1], "z": p["position"][2], "yaw": yaw_of(q), "tilt": min(t, 180 - t), "q": q}

    async def poses(self) -> dict[str, dict]:
        return {n: await self.pose(n) for n in DOMINOES}

    def obstacles(self, poses: dict[str, dict], skip: Optional[str], berth: float = STANDING_BERTH_M) -> list[Geometry]:
        """Every other domino as a box a little bigger than itself: upright ones standing, the
        rest lying along their length (a leaning one gets its full height)."""
        t, w, h = L.DOMINO
        out = []
        for name, p in poses.items():
            if name == skip:
                continue
            state = lie(p["q"])
            if state == "upright":  # a wide berth: brushing a standing domino starts the chain early
                b2 = 2 * berth
                theta, dims, z = p["yaw"], (t + b2, w + b2, h + 0.010), p["z"]
            else:
                r = rot(p["q"])
                theta = heading(r, 2)  # its long axis
                tall = 2 * (p["z"] - L.TABLE_TOP)  # as high as it really stands off the table
                dims, z = (h + 0.004, w + 0.004, tall + 0.004), (tall / 2 + L.TABLE_TOP)
            out.append(Geometry(
                center=Pose(x=p["x"] * 1000, y=p["y"] * 1000, z=z * 1000, o_z=1, theta=theta),
                box=RectangularPrism(dims_mm=Vector3(x=dims[0] * 1000, y=dims[1] * 1000, z=dims[2] * 1000)),
                label=name,
            ))
        return out

    async def move(self, x_m: float, y_m: float, z_mm: float, theta: float, obstacles: list[Geometry], tries: int = 2,
                   ov: tuple[float, float, float] = (0.0, 0.0, -1.0), allow: Sequence[tuple[str, str]] = (),
                   held: Optional[Transform] = None) -> None:
        """The gripper, pointing down, to a world pose along a roughly straight line; if no
        straight path plans, plan freely (tried twice: the planner is randomised)."""
        dest = PoseInFrame(reference_frame="world", pose=Pose(x=x_m * 1000, y=y_m * 1000, z=z_mm, o_x=ov[0], o_y=ov[1], o_z=ov[2], theta=theta))
        state = WorldState(obstacles=[GeometriesInFrame(reference_frame="world", geometries=obstacles)],
                           transforms=[held] if held else [])
        # allow: frame pairs the planner may let touch on this move (it models the fingers fully
        # closed, so a grip on a 15 mm flat domino looks like fingertips in the table)
        allowed = [CollisionSpecification(allows=[CollisionSpecification.AllowedFrameCollisions(frame1=a, frame2=b) for a, b in allow])] if allow else []
        straight = Constraints(linear_constraint=[LinearConstraint(line_tolerance_mm=LINE_TOL_MM, orientation_tolerance_degs=LINE_ORIENT_TOL_DEG)],
                               collision_specification=allowed)
        free = Constraints(collision_specification=allowed) if allowed else None
        try:
            await self.motion.move(component_name=self.gripper_name, destination=dest, world_state=state, constraints=straight)
            return
        except Exception as e:
            if "converge" in str(e):
                raise
            LOGGER.info("no straight path to (%.0f, %.0f, %.0f), planning freely: %s", x_m * 1000, y_m * 1000, z_mm, str(e)[:160])
        for attempt in range(tries):
            try:
                await self.motion.move(component_name=self.gripper_name, destination=dest, world_state=state, constraints=free)
                return
            except Exception as e:
                if attempt == tries - 1:
                    raise
                LOGGER.info("move failed, retrying: %s", str(e)[:160])

    # ---- placing ----

    def held_domino(self, top_over_frame_mm: float) -> Transform:
        """The domino hanging in the fingers, for the planner, in the gripper's frame (+z along
        the tool, x along the fingers): across them its 40 mm width, then its thickness, and its
        height hanging below, 4 mm short so it never touches what it's set down on."""
        t, w, h = (v * 1000 for v in L.DOMINO)
        below_mm = h / 2 - top_over_frame_mm  # its centre, down the tool from the frame
        return Transform(
            reference_frame="held_domino",
            pose_in_observer_frame=PoseInFrame(reference_frame=self.gripper_name, pose=Pose(z=below_mm, o_z=1)),
            physical_object=Geometry(center=Pose(o_z=1), box=RectangularPrism(dims_mm=Vector3(x=w, y=t, z=h - 4)), label="held_domino"),
        )

    @staticmethod
    def grip_theta(yaw: float) -> float:
        """The wrist angle that closes the fingers across a domino's 40 mm width. Pointing down,
        the finger axis sits at world angle 180 - theta; the width runs along yaw + 90."""
        return half_turn(180 - (yaw + 90))

    def on_spot(self, p: dict, spot: tuple[float, float, float]) -> dict:
        off = math.dist((p["x"], p["y"]), spot[:2]) * 1000
        turn = abs(half_turn(p["yaw"] - spot[2]))
        ok = off <= L.PLACE_TOL_MM and turn <= L.PLACE_TOL_DEG and p["tilt"] <= L.UPRIGHT_TOL_DEG
        return {"ok": ok, "off_mm": round(off, 1), "turn_deg": round(turn, 1), "tilt_deg": round(p["tilt"], 1)}

    async def place(self, name: str, spot: tuple[float, float, float]) -> dict:
        """Pick one domino by its top, carry it over its spot, line the held domino up, and
        set it down. Returns where it ended up."""
        poses = await self.poses()
        p = poses[name]
        others = self.obstacles(poses, skip=name)
        theta = self.grip_theta(p["yaw"])
        grip_mm = (p["z"] + L.DOMINO[2] / 2) * 1000 - GRIP_BELOW_TOP_MM
        await self.gripper.open()
        await self.move(p["x"], p["y"], grip_mm + APPROACH_MM, theta, others)
        await self.move(p["x"], p["y"], grip_mm, theta, others)
        await self.gripper.grab()
        await asyncio.sleep(0.15)
        await self.move(p["x"], p["y"], CARRY_MM, theta, others)
        held = await self.pose(name)
        if held["z"] < p["z"] + LIFTED_M:
            await self.gripper.open()
            return {"held": False}
        top_over_frame_mm = (held["z"] + L.DOMINO[2] / 2) * 1000 - CARRY_MM
        carry = self.held_domino(top_over_frame_mm)  # so the planner keeps it off the standing dominoes

        # Over the spot, line up the domino itself (turn, then shift by its error): a wrist turn
        # of +d turns what the fingers hold by -d.
        tx, ty, tyaw = spot
        gx, gy = tx, ty
        theta -= half_turn(tyaw - held["yaw"])
        await self.move(gx, gy, CARRY_MM, theta, others, held=carry)
        for _ in range(ALIGN_STEPS):
            now = await self.pose(name)
            turn = half_turn(tyaw - now["yaw"])
            ex, ey = tx - now["x"], ty - now["y"]
            if abs(turn) > ALIGN_DEG:
                theta -= turn
            elif math.hypot(ex, ey) * 1000 > ALIGN_MM:
                gx, gy = gx + ex, gy + ey
            else:
                break
            await self.move(gx, gy, CARRY_MM, theta, others, held=carry)

        # Set it down gently: most of the way, then ease the last 20 mm; open, let it settle,
        # and lift straight up in two short steps so nothing drags on it.
        release_mm = L.TABLE_TOP * 1000 + RELEASE_GAP_MM + L.DOMINO[2] * 1000 - top_over_frame_mm
        await self.move(gx, gy, release_mm + SETTLE_MM, theta, others, held=carry)
        await self.move(gx, gy, release_mm, theta, others)
        await self.gripper.open()
        await asyncio.sleep(SETTLE_S)
        await self.move(gx, gy, release_mm + 15, theta, [])
        await self.move(gx, gy, release_mm + LIFT_MM, theta, [])
        return {"held": True, **self.on_spot(await self.pose(name), spot)}

    async def push_first(self, first: str, facing: float = L.LINE[0][2]) -> float:
        """Fingers closed, come in behind the first domino and push its top down the path.
        The direction comes from the path (`facing`, the spiral's heading at the first spot), not
        from the domino: a domino looks the same turned 180 degrees, so its own angle can point
        back up the path. Returns the time the push started, for timing the chain."""
        p = await self.pose(first)
        z_mm = L.TABLE_TOP * 1000 + PUSH_HEIGHT_MM + PUSH_FINGERTIP_DROP_MM
        back, through = 0.045, 0.030  # start this far behind its centre, end this far past it
        a = math.radians(facing)
        dx, dy = math.cos(a), math.sin(a)
        poses = await self.poses()
        theta = half_turn(180 - (facing + 90))  # fingers across its face: a flat paddle
        # The push has to get close: a tight margin round the others, none round the one it pushes.
        near = self.obstacles(poses, first, berth=0.004)
        await self.gripper.grab()
        bx, by = p["x"] - dx * back, p["y"] - dy * back
        for above in (80, 160):  # if the way in from just above doesn't plan, come down from higher
            try:
                await self.move(bx, by, z_mm + above, theta, near)
                await self.move(bx, by, z_mm, theta, near)
                break
            except Exception as e:
                LOGGER.info("push %s: no way in from %d mm above: %s", first, above, str(e)[:120])
        else:
            raise RuntimeError(f"couldn't get behind {first} to push it")
        started = time.monotonic()
        await self.move(p["x"] + dx * through, p["y"] + dy * through, z_mm, theta, [])  # straight into it
        await self.move(p["x"] + dx * through, p["y"] + dy * through, z_mm + 120, theta, [])
        await self.gripper.open()
        return started

    # ---- dominoes lying down ----

    async def grip_lying(self, name: str, p: dict, others: list[Geometry], lift_mm: float,
                         offset_m: float = 0.0) -> Optional[tuple[float, float]]:
        """Grip a flat or leaning domino from above, fingers across its 40 mm width (which stays
        level however it lies), offset_m toward one end of its long axis, and lift it. If the
        fingers can't get in there (a neighbour in the way), try the other end. Returns (wrist
        angle, the offset used: + toward its +long-axis end), or None if it didn't come up."""
        r = rot(p["q"])
        along = math.radians(heading(r, 2))
        theta = half_turn(180 - heading(r, 1))  # pointing down, the finger axis sits at 180 - theta
        heights = FLAT_GRIP_MM if lie(p["q"]) == "flat" else (p["z"] * 1000 + 4, p["z"] * 1000 - 4)
        for off in ((offset_m, -offset_m) if offset_m else (0.0,)):
            gx, gy = p["x"] + math.cos(along) * off, p["y"] + math.sin(along) * off
            for grip_mm in heights:
                await self.gripper.open()
                low = [(self.gripper_name, "table")]  # fingertips just over the table (the planner models them fully closed)
                try:
                    await self.move(gx, gy, grip_mm + 60, theta, others)
                    await self.move(gx, gy, grip_mm, theta, others, allow=low)
                except Exception as e:  # no way in at this end or height
                    LOGGER.info("%s: can't reach a grip at offset %.3f, %.0f mm: %s", name, off, grip_mm, str(e)[:120])
                    continue
                await self.gripper.grab()
                await asyncio.sleep(0.15)
                await self.move(gx, gy, lift_mm, theta, others, allow=low)  # it starts down by the table
                if (await self.pose(name))["z"] > p["z"] + LIFTED_M:
                    return theta, off
                await self.gripper.open()
        return None

    async def stand_up(self, name: str) -> dict:
        """Stand a flat domino up at the staging spot. Grip it near one end, lift, turn the wrist
        so that end points +x, then point the gripper along +x: the end swings up, the gripper's
        body reaches back toward the arm over empty table, and the domino hangs upright."""
        poses = await self.poses()
        p = poses[name]
        if lie(p["q"]) != "flat":
            return {"stood": False, "error": f"{name} is {lie(p['q'])}, not flat"}
        others = self.obstacles(poses, skip=name)
        got = await self.grip_lying(name, p, others, STAND_LIFT_MM, offset_m=STAND_OFFSET_M)
        if got is None:
            return {"stood": False, "error": "couldn't get a grip or lift it"}
        theta, off = got
        held = await self.pose(name)
        a_heading = heading(rot(held["q"]), 2) + (0.0 if off > 0 else 180.0)  # the gripped end
        theta += a_heading  # a wrist turn of +d turns the held domino by -d: bring that end round to +x
        hx, hy = held["x"], held["y"]
        await self.move(hx, hy, STAND_LIFT_MM, theta, others)
        side = 90.0 if math.sin(math.radians(theta)) > 0 else -90.0  # keep the fingers where they are
        sx, sy = L.STAGING
        place_mm = L.TABLE_TOP * 1000 + STAND_DROP_MM + L.DOMINO[2] * 1000 / 2 + STAND_OFFSET_M * 1000
        ov = (1.0, 0.0, 0.0)
        await self.move(sx + PAD_BEHIND_TIP_M, sy, STAND_LIFT_MM + 60, side, others, ov=ov)
        await self.move(sx + PAD_BEHIND_TIP_M, sy, place_mm, side, others, ov=ov)
        await self.gripper.open()
        await asyncio.sleep(0.3)
        await self.move(sx - 0.05, sy, place_mm, side, [], ov=ov)  # back the fingers out toward the arm
        await self.move(sx - 0.05, sy, place_mm + 150, side, [], ov=ov)
        now = await self.pose(name)
        return {"stood": lie(now["q"]) == "upright", "state": lie(now["q"]), "tilt_deg": round(now["tilt"], 1)}

    async def lay_flat(self, name: str, target: tuple[float, float]) -> bool:
        """Pick a fallen domino from wherever it lies and lay it flat at target. Neighbours are
        not obstacles: the fallen chain lies shingled, and bumping a domino that's down is fine.
        Returns whether it ended up flat there."""
        p = await self.pose(name)
        got = await self.grip_lying(name, p, [], CARRY_MM)
        if got is None:
            return False
        theta = got[0]
        await self.move(target[0], target[1], CARRY_MM, theta, [])
        held = await self.pose(name)
        r = rot(held["q"])
        # its lowest point under the gripper frame, from how it hangs
        reach = sum(abs(r[2][i]) * L.DOMINO[i] / 2 for i in range(3))
        low_mm = (held["z"] - reach - L.TABLE_TOP) * 1000
        await self.move(target[0], target[1], CARRY_MM - low_mm + CLEAR_DROP_MM, theta, [], allow=[(self.gripper_name, "table")])
        await self.gripper.open()
        await asyncio.sleep(0.3)
        await self.move(target[0], target[1], CARRY_MM, theta, [])
        now = await self.pose(name)
        return lie(now["q"]) == "flat" and math.dist((now["x"], now["y"]), target) < 0.06

    async def reset_one(self, name: str, spot: tuple[float, float, float]) -> dict:
        """Put one knocked-over domino back: lay it flat on the orange staging spot, stand it up
        there, and place it on its spot in the spiral."""
        for _ in range(MAX_TRIES):
            p = await self.pose(name)
            near_staging = math.dist((p["x"], p["y"]), L.STAGING) < 0.06
            if lie(p["q"]) == "upright" and near_staging:
                break  # already standing on the orange spot
            if not (lie(p["q"]) == "flat" and near_staging):
                try:
                    if not await self.lay_flat(name, L.STAGING):
                        continue  # landed badly (on its side, or off the spot): pick it up again
                except Exception as e:
                    LOGGER.warning("lay %s flat: %s", name, e)
                    await self.gripper.open()
                    continue
            try:
                st = await self.stand_up(name)
            except Exception as e:
                LOGGER.warning("stand %s: %s", name, e)
                await self.gripper.open()
                st = {"stood": False}
            if st.get("stood"):
                break
        else:
            return {"held": False, "error": "couldn't stand it back up"}
        try:
            return await self.place(name, spot)
        except Exception as e:
            LOGGER.warning("%s: %s", name, e)
            await self.gripper.open()
            return {"held": False, "error": type(e).__name__}

    async def rebuild(self, order: list[str]) -> dict:
        """After a knock-down: put each domino back in the order they fell. The first one knocked
        over lies on top of the next, so taking them in that order frees each in turn."""
        placements, early, done, recovered = {}, [], [], []
        for i, (name, spot) in enumerate(zip(order, L.LINE)):
            tries = []
            for _ in range(MAX_TRIES):
                r = await self.reset_one(name, spot)
                tries.append(r)
                if r.get("ok"):
                    break
            done.append(name)
            placements[f"spot-{i}"] = {"domino": name, "tries": len(tries), **tries[-1]}
            if not tries[-1].get("ok"):
                break
            if not await self.recover(done[:-1], recovered):
                early = [e["domino"] for e in recovered if not e["ok"]] or ["(too many)"]
                break
        placed = sum(1 for v in placements.values() if v.get("ok"))
        return {"placed": placed, "early_falls": early, "recovered": recovered, "order": done, "placements": placements}

    # ---- commands ----

    async def reset(self, command: Mapping[str, ValueTypes]) -> dict:
        await self.gripper.open()
        await self.world.do_command({"command": "reset"})  # arm home, dominoes back in the pile
        self.last_result, self.knocked_order = None, None
        if command.get("knocked"):
            # a knocked-down spiral, as after a round: stand them on their spots, then push the first for real
            for name, (x, y, yaw) in zip(DOMINOES, L.LINE):
                await self.world.do_command({
                    "command": "set_prop_pose", "prop": name,
                    "position": [x, y, L.STAND_Z + 0.0005], "orientation_wxyz": quat_z(yaw),
                })
            await asyncio.sleep(1.0)
            k = await self.knock(list(DOMINOES))
            self.knocked_order = list(DOMINOES)
            return {"reset": True, "knocked": True, "fallen": k["fallen"], "chain_s": k["chain_s"]}
        if command.get("random") is False:
            return {"reset": True, "seed": None}
        seed = int(command.get("seed", random.randrange(10_000)))
        rng = random.Random(seed)
        spots = L.scatter(rng)  # random spots, far enough apart for the gripper
        for name, (x, y) in zip(DOMINOES, spots):
            yaw = math.radians(rng.uniform(-180, 180)) / 2
            h = math.sqrt(0.5)  # lying flat: a quarter turn about y, then the random yaw about z
            q = [math.cos(yaw) * h, -math.sin(yaw) * h, math.cos(yaw) * h, math.sin(yaw) * h]
            await self.world.do_command({
                "command": "set_prop_pose", "prop": name,
                "position": [x, y, L.FLAT_Z + 0.001],
                "orientation_wxyz": q,
            })
        return {"reset": True, "seed": seed}

    stuck: set = set()

    async def recover(self, placed: list[str], log: list) -> bool:
        """Put back any already-placed domino that got knocked over, from the start of the
        spiral, each via the orange spot onto its own spot. Returns False if one couldn't be."""
        for j, name in enumerate(placed):
            if (await self.pose(name))["tilt"] <= L.FALLEN_DEG:
                continue
            if len(log) >= MAX_RECOVERIES:
                return False
            LOGGER.info("%s at spot %d got knocked over: putting it back", name, j)
            r = await self.reset_one(name, L.LINE[j])
            log.append({"spot": j, "domino": name, "ok": bool(r.get("ok"))})
            if not r.get("ok"):
                return False
        return True

    async def build(self) -> dict:
        """Stand dominoes up from the pile and place them along the path, one spot at a time.
        The roomiest flat domino goes first; one the gripper can't get at is skipped for now."""
        self.stuck = set()
        placements, early, order, recovered = {}, [], [], []
        for i, spot in enumerate(L.LINE):
            if not await self.recover(order, recovered):  # safety net: anything knocked over goes back first
                early = [e["domino"] for e in recovered if not e["ok"]] or ["(too many)"]
                break
            poses = await self.poses()
            used = set(order)
            pile = [n for n, p in poses.items() if n not in used and lie(p["q"]) == "flat" and p["y"] < L.STAGING[1] + 0.05]
            # anything left lying by the orange spot (a stand-up that didn't take) blocks it for every
            # stand-up after: it goes first, and is never set aside
            staged = [n for n, p in poses.items() if n not in used and math.dist((p["x"], p["y"]), L.STAGING) < NEAR_STAGING_M]
            pile = [n for n in pile if n not in staged]
            if not pile and not staged:
                break
            def room(n: str) -> float:  # the gap to its nearest neighbour
                return min(math.dist((poses[n]["x"], poses[n]["y"]), (o["x"], o["y"])) for m, o in poses.items() if m != n)

            # set-aside dominoes go to the back of the line, not out of it
            queue = (staged + sorted((n for n in pile if n not in self.stuck), key=room, reverse=True)
                     + sorted((n for n in pile if n in self.stuck), key=room, reverse=True))
            if not queue:
                break
            name = queue.pop(0)
            tries = []
            for _ in range(MAX_TRIES):
                p = await self.pose(name)
                if lie(p["q"]) != "upright":
                    near = math.dist((p["x"], p["y"]), L.STAGING) < NEAR_STAGING_M
                    on_spot = lie(p["q"]) == "flat" and math.dist((p["x"], p["y"]), L.STAGING) < ON_STAGING_M
                    if near and not on_spot:  # by the spot but not lying flat on it: lay it there properly first
                        try:
                            await self.lay_flat(name, L.STAGING)
                        except Exception as e:
                            LOGGER.warning("lay %s on the staging spot: %s", name, e)
                            await self.gripper.open()
                    try:
                        st = await self.stand_up(name)
                    except Exception as e:
                        LOGGER.warning("stand %s: %s", name, e)
                        await self.gripper.open()
                        st = {"stood": False, "error": type(e).__name__}
                    if not st.get("stood"):
                        tries.append({"held": False, "stand": st})
                        now = await self.pose(name)
                        if math.dist((now["x"], now["y"]), L.STAGING) < NEAR_STAGING_M:
                            continue  # it's by the orange spot now: fix it right away, don't leave it there
                        self.stuck.add(name)  # couldn't get at it in the pile: try another domino for this spot
                        if queue:
                            name = queue.pop(0)
                        continue
                try:
                    r = await self.place(name, spot)
                except Exception as e:
                    LOGGER.warning("%s: %s", name, e)
                    await self.gripper.open()
                    r = {"held": False, "error": type(e).__name__}
                tries.append(r)
                if r.get("ok"):
                    break
            order.append(name)
            placements[f"spot-{i}"] = {"domino": name, "tries": len(tries), **tries[-1]}
            if not tries[-1].get("ok"):
                break
            if not await self.recover(order[:-1], recovered):  # anything knocked over gets put back
                early = [e["domino"] for e in recovered if not e["ok"]] or ["(too many)"]
                break
        placed = sum(1 for v in placements.values() if v.get("ok"))
        return {"placed": placed, "early_falls": early, "recovered": recovered, "order": order, "placements": placements}

    async def knock(self, order: list[str]) -> dict:
        try:
            start = await self.push_first(order[0])  # the chain clock starts as the fingers move in
        except Exception as e:
            LOGGER.warning("push: %s", e)
            await self.gripper.open()
            return {"fallen": 0, "standing": list(order), "chain_s": None, "error": f"couldn't push: {str(e)[:120]}"}
        fell_at = {}
        while time.monotonic() - start < CHAIN_WAIT_S:
            for name in order:
                if name not in fell_at and (await self.pose(name))["tilt"] > L.FALLEN_DEG:
                    fell_at[name] = round(time.monotonic() - start, 2)
            if len(fell_at) == len(order):
                break
            await asyncio.sleep(0.1)
        return {"fallen": len(fell_at), "standing": [n for n in order if n not in fell_at],
                "chain_s": max(fell_at.values()) if fell_at else None}

    async def run_task(self, command: Mapping[str, ValueTypes]) -> dict:
        cycles = max(1, int(command.get("cycles", 1)))  # one round by default; cycles: 2 adds the rebuild
        report, summary, order = [], "", []
        for c in range(cycles):
            t0 = time.monotonic()
            if c == 0 and self.knocked_order:  # reset {"knocked": true}: start with the rebuild
                order, self.knocked_order = self.knocked_order, None
            b = await (self.build() if c == 0 and not order else self.rebuild(order))  # later cycles reset the fallen run
            cyc = {"cycle": c + 1, **b}
            report.append(cyc)
            if b["early_falls"] or b["placed"] < L.N:
                why = (f"{', '.join(b['early_falls'])} fell while building and couldn't be put back" if b["early_falls"]
                       else f"placed {b['placed']}/{L.N}")
                summary = f"cycle {c + 1}: {why}"
                break
            if not await self.recover(b["order"], b["recovered"]):  # one last look before the push
                summary = f"cycle {c + 1}: couldn't put back a knocked-over domino"
                break
            if command.get("push") is False:
                summary = f"cycle {c + 1}: all {L.N} placed; not pushed (push: false)"
                break
            k = await self.knock(b["order"])
            cyc.update(k)
            cyc["build_s"] = round(time.monotonic() - t0, 1)
            if k["fallen"] < L.N:
                summary = f"cycle {c + 1}: {k['fallen']}/{L.N} fell, still standing: {', '.join(k['standing'])}"
                break
            summary = f"cycle {c + 1}: all {L.N} built and fell in {k['chain_s']} s"
            order = b["order"]
        done = sum(1 for cyc in report if cyc.get("fallen") == L.N)
        passed = done == cycles
        return {"passed": passed, "summary": f"{done}/{cycles} cycles complete; last: {summary}",
                "metrics": {"cycles_complete": done, "cycles": report}}

    async def run(self, command: Mapping[str, ValueTypes]) -> dict:
        start = time.monotonic()
        try:
            result = await self.run_task(command)
        except Exception as e:
            LOGGER.exception("run_task failed")
            result = {"passed": False, "summary": f"run_task raised {type(e).__name__}: {e}", "metrics": {}}
        result.setdefault("metrics", {})["run_time_s"] = round(time.monotonic() - start, 2)
        self.last_result = result
        return result

    async def status(self) -> dict:
        return self.last_result or {"passed": None, "summary": "no run yet", "metrics": {}}

    async def do_command(self, command: Mapping[str, ValueTypes], *, timeout: Optional[float] = None, **kwargs) -> Mapping[str, ValueTypes]:
        cmd = command.get("command")
        if cmd == "reset":
            return await self.reset(command)
        if cmd == "run":
            return await self.run(command)
        if cmd == "stand":
            try:
                return await self.stand_up(str(command.get("domino", "domino-0")))
            except Exception as e:
                await self.gripper.open()
                return {"stood": False, "error": f"{type(e).__name__}: {str(e)[:200]}"}
        if cmd == "push":
            poses = await self.poses()
            standing = [n for n in DOMINOES if poses[n]["tilt"] < L.FALLEN_DEG]
            if not standing:
                return {"pushed": False, "error": "nothing standing"}
            # the standing domino nearest the start of the path, pushed along the path there
            i, first = min(((min(range(L.N), key=lambda k: math.dist((poses[n]["x"], poses[n]["y"]), L.LINE[k][:2])), n) for n in standing))
            await self.push_first(first, L.LINE[i][2])
            return {"pushed": first}
        if cmd == "status":
            return await self.status()
        raise ValueError(f"Unknown command {cmd!r}. Use reset, run, push, stand or status.")
