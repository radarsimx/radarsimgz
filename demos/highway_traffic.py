"""
Highway demo: a forward-looking radar on a moving car, with real vehicle models.

The ego car (a sports car) drives along +X at 15 m/s with a 77 GHz FMCW radar on
its front bumper. Around it, all moved by Gazebo (worlds/highway.sdf):

- a pickup ahead in the same lane, slower (closing at 5 m/s)
- a motorcycle overtaking in the passing lane (pulling away at 5 m/s)
- a box truck in the oncoming lane (closing at 30 m/s)
- a tanker parked on the shoulder (static, closing at the ego speed)

Each radar frame is simulated online with sim_radar. The range-Doppler map of
the last frame is saved with ground-truth markers at each vehicle's nearest
point to the radar.

    uv run python demos/highway_traffic.py
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import common  # noqa: E402

common.require_radarsimpy()

import numpy as np  # noqa: E402

import radarsimpy  # noqa: E402
from radarsimpy.gazebo_kit import GazeboRadarSensor, GazeboScene  # noqa: E402
from radarsimpy.simulator import gpu_available  # noqa: E402

WORLD = common.WORLDS / "highway.sdf"

# Longer range and wider velocity span than the simple demos: 0.3 m range
# bins up to 150 m, +/-32 m/s unambiguous velocity, 0.5 m/s velocity bins.
WAVEFORM = {
    "fc": 77e9, "bandwidth": 500e6, "chirp_time": 25e-6,
    "prp": 30e-6, "pulses": 128, "fs": 20e6,
}

# Models in worlds/highway.sdf that are radar targets. The ego car carries the
# radar and is not a target itself; the road is visual only.
TARGETS = ["pickup", "motorcycle", "truck", "tanker"]
# Radar on the ego car's front bumper (the model's nose is at x = 2.7 m).
RADAR_OFFSET = (2.9, 0.0, 0.6)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--frames", type=int, default=10, help="radar frames to simulate")
    parser.add_argument("--period", type=float, default=0.1, help="radar frame period (s)")
    parser.add_argument("--device", default="gpu", choices=["auto", "gpu", "cpu"])
    parser.add_argument(
        "--density", type=float, default=0.25,
        help="ray density in rays per wavelength; 1.0 is about 10x slower than the default",
    )
    parser.add_argument("--gui", action="store_true", help="also open the Gazebo GUI on this server")
    args = parser.parse_args()

    common.require_gazebo()
    print(f"radarsimpy {radarsimpy.__version__}, GPU available: {gpu_available()}")

    scene = GazeboScene(WORLD)
    for name in TARGETS:
        scene.add_target(name, permittivity="PEC")
    scene.set_radar_mount("ego", offset_location=RADAR_OFFSET)
    for entry in scene.targets:
        print(f"  target {entry['path']}: {len(entry['model']['cells'])} triangles")

    tx, rx = common.make_radar_config(WAVEFORM)
    sensor = GazeboRadarSensor(
        tx, rx, scene, frame_period=args.period, device=args.device, density=args.density
    )
    fixture = common.make_fixture(WORLD)
    sensor.attach(fixture)
    fixture.finalize()
    gui = common.launch_gui() if args.gui else None

    start = time.perf_counter()
    try:
        common.run_until(fixture, lambda: len(sensor.frames) >= args.frames, sensor)
    finally:
        if gui is not None:
            gui.terminate()
    wall = time.perf_counter() - start

    common.OUT_DIR.mkdir(exist_ok=True)
    print(f"\n{'t (s)':>6} {'ego x (m)':>9} " + " ".join(f"{n + ' R/v':>14}" for n in TARGETS)
          + f" {'sim (s)':>8}")
    for frame, stats in zip(sensor.frames, sensor.stats):
        truth = common.ground_truth(scene, frame["snapshot"])
        cells = " ".join(f"{rng:6.1f}/{vel:+6.1f}  " for _, rng, vel in truth)
        print(f"{frame['time']:6.2f} {frame['snapshot']['radar'][0][0]:9.2f} {cells} "
              f"{stats['simulate_s']:8.2f}")

    last = sensor.frames[-1]
    rd_db = common.range_doppler(last["baseband"])
    common.save_plot(
        rd_db, f"Highway, t = {last['time']:.2f} s", common.OUT_DIR / "highway_rd.png",
        waveform=WAVEFORM, max_range=100.0, markers=common.ground_truth(scene, last["snapshot"]),
    )
    np.savez_compressed(
        common.OUT_DIR / "highway_frames.npz",
        times=np.array([f["time"] for f in sensor.frames]),
        baseband=np.stack([f["baseband"] for f in sensor.frames]),
        target_names=np.array(TARGETS),
        truth=np.array([[t[1:] for t in common.ground_truth(scene, f["snapshot"])] for f in sensor.frames]),
    )
    mean_sim = np.mean([s["simulate_s"] for s in sensor.stats])
    print(f"\n{len(sensor.frames)} frames in {wall:.1f} s wall time, "
          f"{mean_sim:.2f} s per sim_radar call. Output in {common.OUT_DIR}")


if __name__ == "__main__":
    main()
