"""Build the domino run's machine config from src/models/layout.py.

    python3 tools/build_scene.py [--texture-base-url URL] [--texture-version N]

Writes machine-configs/mujoco.json: a table, the dominoes lying flat in their pile (box props,
each painted with its own face from textures/), markers along the spiral and at the staging
spot, a UR5e with a Robotiq 2F-85, a wrist camera and a scene camera, and the simjam-test service.
"""

import argparse

import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src" / "models"))
import layout as L  # noqa: E402  (src/models/layout.py, shared with run_task)

ROOT = Path(__file__).resolve().parent.parent
MODULE = "hackathons:domino-run"


def config(texture_base: str, version: str) -> dict:
    props = [
        {
            "name": f"domino-{i}", "type": "cube", "size": 1, "scale": list(L.DOMINO),
            "position": [x, y, round(L.FLAT_Z + 0.001, 4)], "orientation_wxyz": [0.707107, 0, 0.707107, 0],  # lying flat
            "mass": L.MASS, "color": L.COLOR, "static_friction": L.FRICTION,
            "texture": f"{texture_base.rstrip('/')}/domino-{i}.png?v={version}",  # cameras see the pips; the 3D viewer uses color
        }
        for i, (x, y) in enumerate(L.PILE)
    ]
    # little markers on the table under each spot in the line, so the plan shows before it's built
    for i, (x, y, yaw) in enumerate(L.LINE):
        h = math.radians(yaw) / 2
        props.append({
            "name": f"spot-{i}", "type": "cube", "size": 1, "scale": [0.024, 0.050, 0.001],
            "position": [round(x, 4), round(y, 4), L.TABLE_TOP + 0.0005], "orientation_wxyz": [round(math.cos(h), 6), 0, 0, round(math.sin(h), 6)],
            "mass": 0.01, "color": [0.2, 0.55, 0.85], "fixed": True,
        })
    props.append({  # the staging spot, where flat dominoes are stood up
        "name": "staging", "type": "cube", "size": 1, "scale": [0.060, 0.060, 0.001],
        "position": [L.STAGING[0], L.STAGING[1], L.TABLE_TOP + 0.0005], "orientation_wxyz": [1, 0, 0, 0],
        "mass": 0.01, "color": [0.85, 0.55, 0.15], "fixed": True,
    })
    namespace, name = MODULE.split(":")
    return {
        "modules": [
            {"type": "registry", "name": "viam-labs_mujoco-sim", "module_id": "viam-labs:mujoco-sim", "version": "latest"},
            {"type": "registry", "name": f"{namespace}_{name}", "module_id": MODULE, "version": "latest"},
        ],
        "components": [
            {"name": "sim-world", "api": "rdk:component:generic", "model": "viam-labs:mujoco-sim:world",
             "attributes": {"props": props}},  # real time: stepping faster bought no speed (planning dominates) and a domino fell early
            {
                "name": "table", "api": "rdk:component:generic", "model": "viam-labs:mujoco-sim:obstacle",
                "frame": {"parent": "world", "translation": {"x": 500, "y": 0, "z": -5}, "geometry": {"type": "box", "x": 900, "y": 1300, "z": 20}},
                "attributes": {"world": "sim-world", "color": [0.36, 0.25, 0.18]},  # dark wood, so the ivory dominoes stand out
            },
            {
                "name": "pick-arm", "api": "rdk:component:arm", "model": "viam-labs:mujoco-sim:arm", "frame": {"parent": "world"},
                "attributes": {"world": "sim-world", "asset": "ur5e", "max_joint_deg_s": 180, "max_joint_deg_s2": 360},  # a real UR5e's top joint speed
            },
            {
                "name": "pick-gripper", "api": "rdk:component:gripper", "model": "viam-labs:mujoco-sim:gripper",
                "frame": {"parent": "pick-arm", "translation": {"x": 0, "y": 0, "z": 155.8}},
                "attributes": {"world": "sim-world", "mount": "pick-arm", "asset": "robotiq_2f85"},
            },
            {
                "name": "wrist-cam", "api": "rdk:component:camera", "model": "viam-labs:mujoco-sim:camera",
                "frame": {"parent": "pick-arm", "translation": {"x": 0, "y": 100, "z": 30}},
                "attributes": {"world": "sim-world", "width": 640, "height": 480},
            },
            {
                "name": "scene-cam", "api": "rdk:component:camera", "model": "viam-labs:mujoco-sim:camera",
                "frame": {"parent": "world", "translation": {"x": 1250, "y": -650, "z": 650}},
                "attributes": {"world": "sim-world", "target": [0.48, 0.05, 0.04], "width": 1280, "height": 720},
            },
        ],
        "services": [
            {"name": "world-state", "api": "rdk:service:world_state_store", "model": "viam-labs:mujoco-sim:world_state", "attributes": {"world": "sim-world"}},
            {
                "name": "simjam-test", "api": "rdk:service:generic", "model": f"{MODULE}:simjam-test",
                "attributes": {"world": "sim-world", "arm": "pick-arm", "gripper": "pick-gripper"},
            },
        ],
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--texture-base-url", default="https://raw.githubusercontent.com/dchen024/domino-run/main/textures")
    ap.add_argument("--texture-version", default="1", help="bump whenever a texture changes; the sim caches texture URLs")
    args = ap.parse_args()
    (ROOT / "machine-configs").mkdir(exist_ok=True)
    cfg = config(args.texture_base_url, args.texture_version)
    (ROOT / "machine-configs" / "mujoco.json").write_text(json.dumps(cfg, indent=2) + "\n")
    reach = max(math.hypot(p[0], p[1]) for p in L.PILE + L.LINE + [L.STAGING])
    print(f"config: {len(cfg['components'])} components, {len(cfg['components'][0]['attributes']['props'])} props; farthest spot {reach * 1000:.0f} mm from the arm")


if __name__ == "__main__":
    main()
