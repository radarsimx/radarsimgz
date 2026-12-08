# RadarSimPy for Gazebo Sim

Examples for running [RadarSimPy](https://github.com/radarsimx/radarsimpy)'s
raw baseband radar simulation on scenes driven by
[Gazebo Sim](https://gazebosim.org) physics.

Gazebo moves the scene; RadarSimPy computes what the radar receives, as ADC
(baseband) samples, so you can run your own range-Doppler, CFAR and angle
processing on them.

The integration itself is the `radarsimpy.gazebo_kit` module, part of
RadarSimPy. This repository is a ready-to-run environment plus four demos. It
is the Gazebo counterpart of
[radarsimis](https://github.com/radarsimx/radarsimis) (NVIDIA Isaac Sim); the
scenes and outputs match, so results can be compared.

- [Requirements](#requirements)
- [Setup](#setup)
- [Run the demos](#run-the-demos)
- [How the demos work](#how-the-demos-work)
- [Use your own world](#use-your-own-world)
- [Troubleshooting](#troubleshooting)

## Requirements

| | |
|---|---|
| OS | Ubuntu 24.04 x86_64 |
| Gazebo | Jetty (gz-sim 10), from packages.osrfoundation.org |
| Python | The system Python 3.12 (Gazebo's Python bindings are built for it) |
| Tools | [uv](https://docs.astral.sh/uv/getting-started/installation/), git |
| RadarSimPy | A version with `radarsimpy.gazebo_kit`, **Linux x86_64 build for Python 3.12** |

Gazebo Harmonic (gz-sim 8) should also work: `gazebo_kit` finds the versioned
module names (`gz.sim8`, ...) too.

## Setup

### 1. Install Gazebo Jetty

Follow the [Gazebo Jetty install guide for Ubuntu](https://gazebosim.org/docs/jetty/install_ubuntu/).
In short:

```bash
sudo apt-get update && sudo apt-get install curl lsb-release gnupg
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt-get update && sudo apt-get install gz-jetty
```

Check that the Python bindings work with the system Python:

```bash
python3 -c "import gz.sim, gz.transport, gz.msgs; print('ok')"
```

### 2. Get this repository and its Python environment

```bash
git clone https://github.com/radarsimx/radarsimgz.git
cd radarsimgz
uv venv --system-site-packages
uv sync
```

`--system-site-packages` lets the environment see the `gz` modules installed
by apt. `uv sync` adds `numpy`, `scipy`, `trimesh` and `matplotlib`.

### 3. Add the RadarSimPy module

RadarSimPy is not installed with pip. It is a compiled folder, `radarsimpy/`,
that goes into your project. `scripts/setup_radarsimpy.py` puts it in place,
checks it is the right build and imports it. The folder is git-ignored.

```bash
# a downloaded, extracted pre-built module
uv run python scripts/setup_radarsimpy.py ~/Downloads/radarsimpy
# or a source build, linked so rebuilds are picked up
uv run python scripts/setup_radarsimpy.py --link ~/src/radarsimpy
```

On success you see `RadarSimPy <version> with gazebo_kit, GPU available: True`.

## Run the demos

| Demo | World | Mode |
|---|---|---|
| [`highway_traffic.py`](demos/highway_traffic.py) | [`highway.sdf`](worlds/highway.sdf): radar on a moving car, four real vehicle models | Online, in-process |
| [`online_moving_vehicle.py`](demos/online_moving_vehicle.py) | [`single_car.sdf`](worlds/single_car.sdf): static radar, one box car | Online, in-process |
| [`offline_trajectory.py`](demos/offline_trajectory.py) | Same box car | Offline, in-process |
| [`live_transport.py`](demos/live_transport.py) | `highway.sdf` running in a separate `gz sim` | Online, transport |

The in-process demos run the Gazebo server inside Python (`gz.sim.TestFixture`).
The server waits while each radar frame is simulated, so no frame is lost and
link velocities come straight from Gazebo's physics. Add `--gui` to open the
Gazebo GUI on the same server.

### Highway traffic

The ego car drives at 15 m/s with a 77 GHz radar on its front bumper. Around
it, Gazebo's `VelocityControl` system moves:

| Vehicle | Where | Speed | Seen by the radar as |
|---|---|---|---|
| Pickup | Ahead, same lane, 27 m | 10 m/s | Closing at 5 m/s |
| Motorcycle | Passing lane, 15 m | 20 m/s | Pulling away at 5 m/s |
| Box truck | Oncoming lane, 70 m | 15 m/s towards you | Closing at 30 m/s |
| Tanker | Parked on the shoulder, 55 m | 0 | Closing at 15 m/s (the ego speed) |

```bash
uv run python demos/highway_traffic.py
```

Each column of the printed table is the ground truth for one vehicle: range
(m) and radial velocity (m/s, + receding) of its point nearest the radar. The
same values are drawn as circles on the range-Doppler map.

| Option | Default | Meaning |
|---|---|---|
| `--frames N` | 10 | Radar frames to simulate |
| `--period S` | 0.1 | Radar frame period (s) |
| `--device` | gpu | `gpu`, `cpu` or `auto` |
| `--density D` | 0.25 | Ray density (rays per wavelength) |
| `--gui` | off | Open the Gazebo GUI on the in-process server |

Files: `out/highway_rd.png` (last frame, with ground-truth markers) and
`out/highway_frames.npz` (`times`, `baseband`, `target_names`, `truth`).

### A single moving car

A box car starts 30 m in front of a static 77 GHz FMCW radar (1 Tx, 4 Rx,
1 GHz sweep, 128 chirps), faces it, drives towards it at 5 m/s and turns at
10 deg/s.

```bash
uv run python demos/online_moving_vehicle.py --frames 10
uv run python demos/offline_trajectory.py
```

The online demo simulates one `sim_radar` call per frame (options as for the
highway demo, `--density` defaults to 1.0) and writes `out/online_rd.png` and
`out/online_frames.npz`. The offline demo records every physics step, then
simulates the frames at `--frames 0.1,0.5,1.0` in one call with motion
interpolated at every ADC sample, and writes `out/offline_rd_<t>.png` and
`out/offline_frames.npz`.

### Live: attach to a running `gz sim`

```bash
GZ_SIM_RESOURCE_PATH=$PWD/assets gz sim -r worlds/highway.sdf
```

```bash
uv run python demos/live_transport.py
```

Poses come from the `/world/highway/pose/info` topic; velocities are
finite-differenced. Gazebo does not wait for the radar, so frames are skipped
when `sim_radar` is slower than the frame period. Use this mode when Gazebo is
started by something else (a launch file, a ROS 2 stack); otherwise prefer the
in-process demos.

## How the demos work

```python
from gz.sim import TestFixture
from radarsimpy.gazebo_kit import GazeboScene, GazeboRadarSensor

# 1. Read the radar targets' geometry from the SDF world.
scene = GazeboScene("worlds/highway.sdf")
scene.add_target("pickup", permittivity="PEC")       # a whole model
scene.set_radar_mount("ego", offset_location=(2.9, 0, 0.6))  # radar looks along +X

# 2. Hook the sensor into the server BEFORE finalizing it.
tx, rx = common.make_radar_config()                 # ordinary Transmitter/Receiver
sensor = GazeboRadarSensor(tx, rx, scene, frame_period=0.1, device="gpu")
fixture = TestFixture("worlds/highway.sdf")
sensor.attach(fixture)
fixture.finalize()

# 3. Run Gazebo. A frame is simulated each time one is due.
while len(sensor.frames) < 10:
    fixture.server().run(True, 10, False)
baseband = sensor.frames[-1]["baseband"]            # (Rx, chirps, samples)
```

The offline demo uses `GazeboTrajectoryRecorder(scene)` in place of the
sensor, then `recorder.to_simulation(tx, rx, frame_time=[...])` and one
`sim_radar` call. The live demo passes
`pose_source=GzTransportPoseSource("highway")` to the scene, calls
`sensor.attach()` without a fixture, and `sensor.poll()` in its own loop.

## Use your own world

- **Targets.** `scene.add_target("model")` merges all links of a top-level
  model into one rigid target. Use `"model::link"` for a link that moves on its
  own (wheels, rotors). Keyword arguments such as `permittivity` or `density`
  are passed to RadarSimPy. `source="collision"` reads collision geometry
  instead of visuals.
- **Geometry.** `box`, `sphere`, `cylinder`, `capsule`, `ellipsoid` and `mesh`
  (STL and OBJ; Collada needs `pycollada`) are read. `<include>` and
  `model://` URIs are resolved through `GZ_SIM_RESOURCE_PATH`, and Fuel models
  through the local Fuel cache (run the world once with `gz sim` to download
  them).
- **Radar mount.** Any model or link: `scene.set_radar_mount("ego",
  offset_location=(2.0, 0, 0.5))`. The radar looks along the body's +X axis;
  `offset_rotation` (deg) turns it.
- **Motion.** Anything that moves links in Gazebo works: physics, controllers,
  `VelocityControl`, ROS 2 commands. The demo worlds turn gravity off and use
  no colliders so the vehicles keep their speed.

## Troubleshooting

**`Gazebo Python Bindings Required`** — `python3 -c "import gz.sim"` must work
with the system Python, and `.venv` must be created with
`uv venv --system-site-packages` (delete `.venv` and recreate it if not).

**`No RadarSimPy module in ...`** — run `scripts/setup_radarsimpy.py`.

**`... has no gazebo_kit`** — your RadarSimPy predates Gazebo support. Use a
newer release, or build RadarSimPy from source.

**`Cannot resolve 'model://models/...'`** — the demos set
`GZ_SIM_RESOURCE_PATH` themselves; when you start `gz sim` yourself, set it to
this repository's `assets/` folder.

**`No message on /world/highway/pose/info`** (live demo) — start
`gz sim -r worlds/highway.sdf` first, in the same network/partition
(`GZ_PARTITION`) as the demo.

**`GPU available: False`** — RadarSimPy cannot use the GPU. Use
`--device cpu` or `--device auto`.
