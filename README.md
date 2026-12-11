# Domino Run

![The arm stands four dominoes up from a pile, builds the spiral and knocks it down (9.3x speed)](media/demo.gif)

A UR5e arm with a Robotiq 2F-85 gripper sets up a domino run and knocks it down.
Four dominoes, each with its own random pip face, start lying flat in a random pile.
The robot picks each one up lying down, stands it upright on an orange staging spot,
then sets it on a spiral marked on the table, turned to face along the curve. Then it
pushes the first one and watches the chain fall. A run passes when every domino is
placed without knocking any over early, and then they all fall. Ask for a second round
and it puts the fallen dominoes back, in the order they fell, and knocks them down again.

- Simulator: MuJoCo in the cloud (also runs on a laptop)
- Module: `hackathons:domino-run`
- Team: DIAM
- Video: [30-second demo (9.3x speed): stand up from the pile, build the spiral, knock it down, put them back, knock it down again](https://github.com/dchen024/domino-run/blob/main/media/demo.mp4)

## Run it

You need a Viam account and a browser. Nothing installs on your computer.

1. In the [Viam app](https://app.viam.com), create a machine, then click **Simulate** on its page. Wait for **ONLINE** (about a minute).
2. **CONFIGURE** tab → **JSON** view. Simulate added a `"fragments"` entry (a fake arm that keeps the cloud sim awake): keep it, and paste everything else from [`machine-configs/mujoco.json`](machine-configs/mujoco.json) next to it, so the JSON has `fragments`, `modules`, `components` and `services`. **Save**.
3. **LOGS** tab: the first start downloads the MuJoCo module and this one (about a minute), then loads the scene: a dark table, four dominoes lying in a pile, blue markers for the spiral and an orange square for the staging spot.
4. To watch: **CONFIGURE** → `scene-cam` → **Test** panel → **Add to quick test**, so the camera shows on every tab.

On a laptop instead: an Apple Silicon Mac or Linux x86_64 with viam-server installed, the same config, no Simulate step and no fragment.

## Run the task

Send these to the `simjam-test` service (CONTROL or CONFIGURE tab, the service's **DoCommand** box):

| Command | Does | Returns |
| --- | --- | --- |
| `{"command": "reset"}` | Dominoes back in the pile, scattered at random spots and angles | `{"reset": true, "seed": n}` |
| `{"command": "reset", "seed": 7}` | The same pile as every other reset with seed 7 | `{"reset": true, "seed": 7}` |
| `{"command": "run"}` | One round: build from the pile, knock it down (about 2-3 min) | `{"passed", "summary", "metrics"}` |
| `{"command": "run", "cycles": 2}` | Then put the fallen dominoes back and knock them down again (about 5 min) | as `run` |
| `{"command": "reset", "knocked": true}` | Start from a knocked-down spiral instead: the next `run` begins with putting them back | `{"reset": true, "knocked": true, ...}` |
| `{"command": "run", "push": false}` | Build once and stop, to look before it falls | as `run` |
| `{"command": "push"}` | Push the first domino of whatever's standing | `{"pushed": "domino-n"}` |
| `{"command": "stand", "domino": "domino-3"}` | Stand one flat domino up on the orange spot | `{"stood": true, ...}` |
| `{"command": "status"}` | | The last `run` result |

**What `run` does** ([`src/models/simjam_test.py`](src/models/simjam_test.py)):

1. **Stand a domino up.** It takes the roomiest flat domino in the pile (one it can't get at is left for later). Pointing down, it grips the domino across its 40 mm width just above the table, near one end, and lifts. It turns the wrist so that end points away from the arm, then turns the gripper to point sideways along it: that end swings up and the domino hangs upright. It sets it down on the orange spot and backs away.
2. **Place it.** It picks the standing domino by its top, carries it over its spot on the spiral, lines up the domino it's holding (its real position and angle, read from the sim, to within 2 mm and 2 degrees), lowers it most of the way, eases the last 2 cm, opens, waits for it to settle and lifts straight up. While carrying, the motion planner knows about the domino in the fingers and keeps 2 cm clear of every standing domino.
3. **Repeat** for every spot. Anything left lying by the orange spot is dealt with first, and anything knocked over by accident is put back.
4. **Knock it down.** With the fingers closed it comes in behind the first domino and pushes its top along the path, then times the chain.
5. **Round two** (with `"cycles": 2`). The first domino knocked over lies on top of the next, so it takes them in the order they fell: each is laid flat on the orange spot, stood up there and put back on its own spot. Then it knocks the spiral down again.

**Pass or fail.** A round passes when every domino is placed within 4 mm and 5 degrees of its spot and standing (either way up), none falls before the push, and after the push every one is down (tilted past 45 degrees). `passed` is true only if every round asked for passes. The metrics give, per round, each domino's placement error and tries, anything recovered, and the chain time.

**Pass rate.** One round (`run`), module 0.0.16 on a Viam cloud sim, seeds 1 to 4: 4 of 4 passed. Every domino was stood up and placed on the first try, none fell early, all four fell in 2.2 s, and a run took 134-148 s. Two rounds (`"cycles": 2`), seed 1: passed, every domino placed on the first try in both rounds (the second puts them back via the orange spot), both chains fell in 2.2 s, 300 s in all.

**More dominoes.** Four keep a demo run to about 2½ minutes, but the count is one setting: `N` in [`src/models/layout.py`](src/models/layout.py). Change it, run `python3 tools/build_scene.py` to regenerate `machine-configs/mujoco.json`, and paste the new config. The same code has built and knocked down 12 dominoes on a longer spiral and 15 on an S-curve. Each domino adds about 30 seconds, mostly motion planning.

## The scene

| | |
| --- | --- |
| Dominoes | 4, 90 x 40 x 15 mm, each painted with its own face: random pips 0-6 per half ([`tools/make_textures.py`](tools/make_textures.py)) |
| Path | A spiral winding inward from 20 cm radius, 11 cm between loops, one domino per 54 mm of path ([`src/models/layout.py`](src/models/layout.py)) |
| Pile | Random spots in front of the arm, at random angles, at least 10 cm apart so the open gripper fits round each one |

[`tools/physics_test.py`](tools/physics_test.py) checks the physics in plain MuJoCo: the chain carries round turns down to 9 cm radius, and it falls all the way in 10 of 10 runs even with 4 mm / 5 degree placement errors.

## What can go wrong

- **A `run` from the CLI times out after 10 minutes.** The Viam CLI gives up on one command then, though the run carries on in the module: send `{"command": "status"}` for the result. One round of four takes about 2-3 minutes, two about 5.
- **Dominoes look plain in the 3D SCENE tab.** That viewer draws props in their color; the pips are a texture only cameras show. Use `scene-cam`.
- **The planner refuses a move** (logs: "all IK solutions failed constraints"). The run tries another way in, another domino, or another end of the domino; a round fails only if it runs out of options.
- **Changed a texture and nothing changed.** The sim caches texture URLs: bump `--texture-version` in [`tools/build_scene.py`](tools/build_scene.py) and paste the new config.
- **Don't use `viam machines part restart` on a cloud sim**: it shuts the sim down until you click Simulate again.

## Assets

The domino faces in [`textures/`](textures) are drawn by [`tools/make_textures.py`](tools/make_textures.py) and are under this repo's Apache-2.0 license. Everything else is a plain box prop or comes from the [`viam-labs:mujoco-sim`](https://github.com/viam-labs/viam-mujoco-sim) module.

## Develop

| Do | Command, from this directory |
| --- | --- |
| Change sizes, path or pile | Edit [`src/models/layout.py`](src/models/layout.py); `run_task` and the generator both read it |
| Regenerate the config | `python3 tools/build_scene.py` |
| Redraw the domino faces | `uv run --with pillow python tools/make_textures.py` |
| Check the physics in plain MuJoCo | `uv run --with mujoco --with numpy python tools/physics_test.py` |
| Publish a version | `viam module build start --version <x.y.z> --from-source --wait` |
| Build locally | `./setup.sh && ./build.sh` |

A machine set to `"version": "latest"` picks up each new release on its own. Config changes (the scene) need the new `mujoco.json` pasted in.

## License

Apache-2.0. See [LICENSE](LICENSE).
