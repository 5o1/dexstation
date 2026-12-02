# dexstation

dexstation is a Python simulation collection runtime and local web console for dexterous manipulation. It connects input plugins, workbench and task profiles, physics, video, and layered episode recording. This initial release includes simulation and inputs. Real-robot mode, device drivers, and station services are not included.

## Install

Use an isolated environment. The pinned simulation wheel requires **CPython 3.10 on Linux x86_64, glibc 2.35 or newer**. Install from this source snapshot:

```bash
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install '.[web,sim]'
```

The `sim` extra uses [xbox-gamepad-physics v0.6.0](https://github.com/5o1/xbox_gamepad_physics/releases/tag/v0.6.0) on CPython 3.11 and 3.12 for Linux x86-64 with glibc 2.35 or newer. Its `robotwin` dependency pins [SAPIEN 3.1.0.dev0+concon.physx5.11.a6](https://github.com/5o1/SAPIEN/releases/tag/3.1.0.dev0-concon.physx5.11.a6) by wheel SHA-256. Use CPython 3.12 for the RoboStack Humble station. Python 3.10 retains the legacy a5/v0.5.1 simulation dependencies. Build resources with the ZIP for the corresponding gamepad release.

## Two reference examples

**LinkerTA + Manus input:** the public input example uses `manus_anatomical` and the maintained G20 reference models. Independently install compatible ROS2 `rclpy`, `sensor_msgs`, and `manus_ros2_msgs` packages. See the [input tutorial](docs/user/anatomical-retarget.md) and [file-level provenance](src/dexstation/inputs/linkerta_assets/PROVENANCE.md). Hardware input startup requires explicit authorization; tests use constructed messages.

**Simulated AR5 0.8 + G20 bench:** select workbench `ar5_08_g20_bench_bimanual` with task `empty`, `tabletop_cube_grasp`, or `xbox_gamepad_v3_4`. Reference calibration, poses, gains, and limits ship unchanged and require validation for your setup. External vendor assets are downloaded by users, not redistributed:

```bash
export DEXSTATION_WORKSPACE="$PWD/workspace"
export DEXSTATION_DATA="$PWD/data"
python scripts/fetch_resources.py --workspace "$DEXSTATION_WORKSPACE"
cp configs/site.example.json site.local.json
export DEXSTATION_SITE_CONFIG="$PWD/site.local.json"
dexstation-server --host 127.0.0.1 --port 8780
```

Fetching verifies pinned files; it does not extract archives, derive models, or install environments. Prepare the gamepad release resources with its upstream build tools and configure `simulation.resources`; `scripts/derive_ar5_08_arms.py` and `scripts/derive_g20_l25_hands.py` prepare the paired arm and hand descriptions. See [resource notes](references/robot_assets.md) and [collection usage](docs/user/collection.md). `linker-sim-assets` has **no license file published upstream** at the recorded pins; users must arrange the right to use its assets. The AR5 arms and L25 joint parameters use that source. Fresh-machine rendering and physical calibration have not been validated by this release assembly.

## Interfaces and data

The [architecture](docs/dev/architecture.md), [plugin guide](docs/dev/add-a-task.md), and [HTTP API](docs/api/http.md) describe the implemented interfaces. Plugins use the five stable entry-point groups: `dexstation.sources`, `dexstation.backends`, `dexstation.object_types`, `dexstation.channel_types`, and `dexstation.tasks`. Public extension types are exported by [`dexstation.api`](docs/api/python.md).

The API is `/api/v1`. New simulation episodes use `dexhand-episode-v3` with an explicit hand motor convention and per-camera video metadata. The reader also supports v1 and v2 recordings. See the [format inventory](docs/api/formats.md) for layer and input formats. `dexstation-recover` repairs interrupted recordings while retaining a backup. Optional LeRobot v3 export requires known input targets.

Run hardware-free checks with `PYTHONPATH=src python -m pytest tests`. See [CONTRIBUTING.md](CONTRIBUTING.md), [MIT license](LICENSE), and [third-party notices](THIRD_PARTY_NOTICES.md).
