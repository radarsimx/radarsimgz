"""
Online demo: RadarSimPy simulates one radar frame per 0.1 s of Gazebo time.

A box car drives towards a static radar while turning. Gazebo runs in this
process; each radar frame captures the car's pose and physics velocities and
runs sim_radar while the server waits.

    uv run python demos/online_moving_vehicle.py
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

WORLD = common.WORLDS / "single_car.sdf"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--frames", type=int, default=10, help="radar frames to simulate")
    parser.add_argument("--period", type=float, default=0.1, help="radar frame period (s)")
    parser.add_argument("--device", default="gpu", choices=["auto", "gpu", "cpu"])
    parser.add_argument(
        "--density", type=float, default=1.0,
        help="ray density in rays per wavelength; lower is faster (0.25 is about 15x faster)",
    )
    parser.add_argument("--gui", action="store_true", help="also open the Gazebo GUI on this server")
    args = parser.parse_args()

    common.require_gazebo()
    print(f"radarsimpy {radarsimpy.__version__}, GPU available: {gpu_available()}")

    scene = GazeboScene(WORLD)
    scene.add_target("car", permittivity="PEC")
    scene.set_radar_mount("radar")
    print(f"pose source: {type(scene.pose_source).__name__}, "
          f"car mesh: {len(scene.targets[0]['model']['cells'])} triangles")

    tx, rx = common.make_radar_config()
    sensor = GazeboRadarSensor(
        tx, rx, scene, frame_period=args.period, device=args.device, density=args.density
    )

    # Callbacks go on the fixture before it is finalized.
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
    print(f"\n{'t (s)':>6} {'car x (m)':>9} {'v_x (m/s)':>9} {'yaw rate':>9} "
          f"{'peak R (m)':>10} {'peak v (m/s)':>12} {'sim (s)':>8}")
    for frame, stats in zip(sensor.frames, sensor.stats):
        location, _, velocity, omega = frame["snapshot"]["targets"][0]
        rd_db = common.range_doppler(frame["baseband"])
        peak_range, peak_velocity = common.peak(rd_db)
        print(f"{frame['time']:6.2f} {location[0]:9.2f} {velocity[0]:9.2f} "
              f"{np.degrees(omega[2]):9.2f} {peak_range:10.2f} {peak_velocity:12.2f} "
              f"{stats['simulate_s']:8.3f}")

    last = sensor.frames[-1]
    rd_db = common.range_doppler(last["baseband"])
    common.save_plot(rd_db, f"Online, t = {last['time']:.2f} s", common.OUT_DIR / "online_rd.png")
    np.savez_compressed(
        common.OUT_DIR / "online_frames.npz",
        times=np.array([f["time"] for f in sensor.frames]),
        baseband=np.stack([f["baseband"] for f in sensor.frames]),
        car_location=np.stack([f["snapshot"]["targets"][0][0] for f in sensor.frames]),
        car_velocity=np.stack([f["snapshot"]["targets"][0][2] for f in sensor.frames]),
    )
    mean_sim = np.mean([s["simulate_s"] for s in sensor.stats])
    print(f"\n{len(sensor.frames)} frames in {wall:.1f} s wall time, "
          f"{mean_sim * 1e3:.0f} ms per sim_radar call. Output in {common.OUT_DIR}")


if __name__ == "__main__":
    main()
