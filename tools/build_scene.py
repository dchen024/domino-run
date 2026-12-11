"""Build the domino run's machine config from src/models/layout.py.

    python3 tools/build_scene.py

Writes machine-configs/mujoco.json: a table, ten dominoes standing in their rack, a UR5e
with a Robotiq 2F-85, a wrist camera and a scene camera, and the simjam-test service.
The dominoes are plain box props, so there are no meshes to host.
"""

import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src" / "models"))
import layout as L  # noqa: E402  (src/models/layout.py, shared with run_task)

ROOT = Path(__file__).resolve().parent.parent
MODULE = "hackathons:domino-run"


def config() -> dict:
    props = [
        {
            "name": f"domino-{i}", "type": "cube", "size": 1, "scale": list(L.DOMINO),
            "position": [x, y, round(L.STAND_Z + 0.0005, 4)], "orientation_wxyz": [1, 0, 0, 0],
            "mass": L.MASS, "color": L.COLOR, "static_friction": L.FRICTION,
        }
        for i, (x, y) in enumerate(L.RACK)
    ]
    # little markers on the table under each spot in the line, so the plan shows before it's built
    for i, (x, y) in enumerate(L.LINE):
        props.append({
            "name": f"spot-{i}", "type": "cube", "size": 1, "scale": [0.024, 0.050, 0.001],
            "position": [x, y, L.TABLE_TOP + 0.0005], "orientation_wxyz": [1, 0, 0, 0],
            "mass": 0.01, "color": [0.2, 0.55, 0.85], "fixed": True,
        })
    namespace, name = MODULE.split(":")
    return {
        "modules": [
            {"type": "registry", "name": "viam-labs_mujoco-sim", "module_id": "viam-labs:mujoco-sim", "version": "latest"},
            {"type": "registry", "name": f"{namespace}_{name}", "module_id": MODULE, "version": "latest"},
        ],
        "components": [
            {"name": "sim-world", "api": "rdk:component:generic", "model": "viam-labs:mujoco-sim:world", "attributes": {"props": props}},
            {
                "name": "table", "api": "rdk:component:generic", "model": "viam-labs:mujoco-sim:obstacle",
                "frame": {"parent": "world", "translation": {"x": 500, "y": 0, "z": -5}, "geometry": {"type": "box", "x": 900, "y": 1300, "z": 20}},
                "attributes": {"world": "sim-world", "color": [0.36, 0.25, 0.18]},  # dark wood, so the ivory dominoes stand out
            },
            {
                "name": "pick-arm", "api": "rdk:component:arm", "model": "viam-labs:mujoco-sim:arm", "frame": {"parent": "world"},
                "attributes": {"world": "sim-world", "asset": "ur5e", "max_joint_deg_s": 120, "max_joint_deg_s2": 240},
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
                "frame": {"parent": "world", "translation": {"x": 1200, "y": -800, "z": 700}},
                "attributes": {"world": "sim-world", "target": [0.5, 0.0, 0.05], "width": 1280, "height": 720},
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
    (ROOT / "machine-configs").mkdir(exist_ok=True)
    cfg = config()
    (ROOT / "machine-configs" / "mujoco.json").write_text(json.dumps(cfg, indent=2) + "\n")
    reach = max(math.hypot(x, y) for x, y in L.RACK + L.LINE)
    print(f"config: {len(cfg['components'])} components, {len(cfg['components'][0]['attributes']['props'])} props; farthest spot {reach * 1000:.0f} mm from the arm")


if __name__ == "__main__":
    main()
