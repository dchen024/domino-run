"""The simjam-test service for the domino run.

A UR5e with a Robotiq 2F-85 takes fifteen dominoes from a rack, stands them along an S
across the table (54 mm apart along the path, each turned to face along it), then pushes the
first one over. A passing run places all fifteen without knocking any over early, and then
all fifteen fall.

    {"command": "reset"}                  -> dominoes back in the rack, jittered and turned (seedable)
    {"command": "reset", "seed": 7}       -> the same rack as any other reset with seed 7
    {"command": "reset", "random": false} -> the rack lined up square
    {"command": "run"}                    -> place them all, push the first: {"passed", "summary", "metrics"}
    {"command": "run", "push": false}     -> place them and stop, to look before they fall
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
from viam.proto.common import GeometriesInFrame, Geometry, Pose, PoseInFrame, RectangularPrism, ResourceName, Vector3, WorldState
from viam.proto.service.motion import Constraints, LinearConstraint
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
LIFTED_M = 0.04
ALIGN_MM, ALIGN_DEG, ALIGN_STEPS = 2.0, 2.0, 3  # the chain carries through 4 mm / 5 deg errors
MAX_TRIES = 3  # per domino: place, then re-pick and re-place one that's off its spot
PUSH_HEIGHT_MM = 70  # push the first domino here, well over its centre of mass
PUSH_FINGERTIP_DROP_MM = 17.7  # closed fingertips sit this far under the frame
CHAIN_WAIT_S = 4.0
LINE_TOL_MM, LINE_ORIENT_TOL_DEG = 40, 30


def yaw_of(q: Sequence[float]) -> float:
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def tilt_of(q: Sequence[float]) -> float:
    _, x, y, _ = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def quat_z(deg: float) -> list[float]:
    h = math.radians(deg) / 2
    return [math.cos(h), 0.0, 0.0, math.sin(h)]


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
        return {"x": p["position"][0], "y": p["position"][1], "z": p["position"][2], "yaw": yaw_of(q), "tilt": tilt_of(q)}

    async def poses(self) -> dict[str, dict]:
        return {n: await self.pose(n) for n in DOMINOES}

    def obstacles(self, poses: dict[str, dict], skip: Optional[str]) -> list[Geometry]:
        """Every other domino, upright or not, as a box a little bigger than itself."""
        t, w, h = L.DOMINO
        out = []
        for name, p in poses.items():
            if name == skip:
                continue
            out.append(Geometry(
                center=Pose(x=p["x"] * 1000, y=p["y"] * 1000, z=p["z"] * 1000, o_z=1, theta=p["yaw"]),
                box=RectangularPrism(dims_mm=Vector3(x=t * 1000 + 8, y=w * 1000 + 8, z=h * 1000 + 8)),
                label=name,
            ))
        return out

    async def move(self, x_m: float, y_m: float, z_mm: float, theta: float, obstacles: list[Geometry], tries: int = 2) -> None:
        """The gripper, pointing down, to a world pose along a roughly straight line; if no
        straight path plans, plan freely (tried twice: the planner is randomised)."""
        dest = PoseInFrame(reference_frame="world", pose=Pose(x=x_m * 1000, y=y_m * 1000, z=z_mm, o_x=0, o_y=0, o_z=-1, theta=theta))
        state = WorldState(obstacles=[GeometriesInFrame(reference_frame="world", geometries=obstacles)])
        straight = Constraints(linear_constraint=[LinearConstraint(line_tolerance_mm=LINE_TOL_MM, orientation_tolerance_degs=LINE_ORIENT_TOL_DEG)])
        try:
            await self.motion.move(component_name=self.gripper_name, destination=dest, world_state=state, constraints=straight)
            return
        except Exception as e:
            if "converge" in str(e):
                raise
            LOGGER.info("no straight path to (%.0f, %.0f, %.0f), planning freely: %s", x_m * 1000, y_m * 1000, z_mm, str(e)[:160])
        for attempt in range(tries):
            try:
                await self.motion.move(component_name=self.gripper_name, destination=dest, world_state=state)
                return
            except Exception as e:
                if attempt == tries - 1:
                    raise
                LOGGER.info("move failed, retrying: %s", str(e)[:160])

    # ---- placing ----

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

        # Over the spot, line up the domino itself (turn, then shift by its error): a wrist turn
        # of +d turns what the fingers hold by -d.
        tx, ty, tyaw = spot
        gx, gy = tx, ty
        theta -= half_turn(tyaw - held["yaw"])
        await self.move(gx, gy, CARRY_MM, theta, others)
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
            await self.move(gx, gy, CARRY_MM, theta, others)

        release_mm = L.TABLE_TOP * 1000 + RELEASE_GAP_MM + L.DOMINO[2] * 1000 - top_over_frame_mm
        await self.move(gx, gy, release_mm, theta, others)
        await self.gripper.open()
        await asyncio.sleep(0.2)
        await self.move(gx, gy, release_mm + LIFT_MM, theta, [])
        return {"held": True, **self.on_spot(await self.pose(name), spot)}

    async def push_first(self, first: str) -> float:
        """Fingers closed, come in behind the first domino and push its top along its facing.
        Returns the time the push started, for timing the chain."""
        p = await self.pose(first)
        z_mm = L.TABLE_TOP * 1000 + PUSH_HEIGHT_MM + PUSH_FINGERTIP_DROP_MM
        back, through = 0.045, 0.030  # start this far behind its centre, end this far past it
        a = math.radians(p["yaw"])
        dx, dy = math.cos(a), math.sin(a)
        poses = await self.poses()
        theta = half_turn(180 - (p["yaw"] + 90))  # fingers across its face: a flat paddle
        await self.gripper.grab()
        await self.move(p["x"] - dx * back, p["y"] - dy * back, z_mm + 80, theta, self.obstacles(poses, None))
        await self.move(p["x"] - dx * back, p["y"] - dy * back, z_mm, theta, self.obstacles(poses, None))
        started = time.monotonic()
        await self.move(p["x"] + dx * through, p["y"] + dy * through, z_mm, theta, [])  # straight into it
        await self.move(p["x"] + dx * through, p["y"] + dy * through, z_mm + 120, theta, [])
        await self.gripper.open()
        return started

    # ---- commands ----

    async def reset(self, command: Mapping[str, ValueTypes]) -> dict:
        await self.gripper.open()
        await self.world.do_command({"command": "reset"})  # arm home, dominoes back in the rack
        self.last_result = None
        if command.get("random") is False:
            return {"reset": True, "seed": None}
        seed = int(command.get("seed", random.randrange(10_000)))
        rng = random.Random(seed)
        for name, (x, y) in zip(DOMINOES, L.RACK):
            await self.world.do_command({
                "command": "set_prop_pose", "prop": name,
                "position": [x + rng.uniform(-L.RACK_JITTER_M, L.RACK_JITTER_M), y + rng.uniform(-L.RACK_JITTER_M, L.RACK_JITTER_M), L.STAND_Z + 0.0005],
                "orientation_wxyz": quat_z(rng.uniform(-L.RACK_TURN_DEG, L.RACK_TURN_DEG)),
            })
        return {"reset": True, "seed": seed}

    async def run_task(self, command: Mapping[str, ValueTypes]) -> dict:
        placements, early = {}, []
        for i, (name, spot) in enumerate(zip(DOMINOES, L.LINE)):
            tries = []
            for _ in range(MAX_TRIES):
                try:
                    r = await self.place(name, spot)
                except Exception as e:
                    LOGGER.warning("%s: %s", name, e)
                    await self.gripper.open()
                    r = {"held": False, "error": type(e).__name__}
                tries.append(r)
                if r.get("ok"):
                    break
            placements[name] = {"tries": len(tries), **tries[-1]}
            # nothing already in the line may have fallen
            for prev in DOMINOES[:i]:
                if (await self.pose(prev))["tilt"] > L.FALLEN_DEG and prev not in early:
                    early.append(prev)
            if early or not tries[-1].get("ok"):
                break
        placed = sum(1 for v in placements.values() if v.get("ok"))
        metrics = {"placed": placed, "early_falls": early, "placements": placements}
        if early or placed < L.N:
            why = f"{', '.join(early)} fell while setting up" if early else f"couldn't place {DOMINOES[placed]}"
            return {"passed": False, "summary": f"{placed}/{L.N} placed; {why}", "metrics": metrics}
        if command.get("push") is False:
            return {"passed": False, "summary": f"all {L.N} placed; not pushed (push: false)", "metrics": metrics}

        start = await self.push_first(DOMINOES[0])  # the chain clock starts as the fingers move in
        fell_at = {}
        while time.monotonic() - start < CHAIN_WAIT_S:
            for name in DOMINOES:
                if name not in fell_at and (await self.pose(name))["tilt"] > L.FALLEN_DEG:
                    fell_at[name] = round(time.monotonic() - start, 2)
            if len(fell_at) == L.N:
                break
            await asyncio.sleep(0.1)
        fallen = len(fell_at)
        standing = [n for n in DOMINOES if n not in fell_at]
        metrics.update({"fallen": fallen, "standing": standing, "chain_s": max(fell_at.values()) if fell_at else None})
        passed = fallen == L.N
        summary = (f"all {L.N} placed and all {L.N} fell in {metrics['chain_s']} s" if passed
                   else f"all {L.N} placed; {fallen}/{L.N} fell, still standing: {', '.join(standing)}")
        return {"passed": passed, "summary": summary, "metrics": metrics}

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
        if cmd == "push":
            standing = [n for n in DOMINOES if (await self.pose(n))["tilt"] < L.FALLEN_DEG]
            if not standing:
                return {"pushed": False, "error": "nothing standing"}
            await self.push_first(standing[0])
            return {"pushed": standing[0]}
        if cmd == "status":
            return await self.status()
        raise ValueError(f"Unknown command {cmd!r}. Use reset, run, push or status.")
