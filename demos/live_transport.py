"""
Live demo: simulate radar frames for a `gz sim` that is already running.

Start the highway world in another terminal first (from this folder):

    GZ_SIM_RESOURCE_PATH=$PWD/assets gz sim -r worlds/highway.sdf

then:

    uv run python demos/live_transport.py

Poses come from the /world/highway/pose/info topic and velocities are
finite-differenced. Gazebo does not wait for the radar, so when one sim_radar
call takes longer than the frame period, frames are skipped. Lower
real_time_factor in the world file, or lengthen --period, to keep up.
"""

import argparse
import sys
import time
import warnings
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import common  # noqa: E402

common.require_radarsimpy()

import numpy as np  # noqa: E402

from radarsimpy.gazebo_kit import GazeboRadarSensor, GazeboScene, GzTransportPoseSource  # noqa: E402

from highway_traffic import RADAR_OFFSET, TARGETS, WAVEFORM, WORLD  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--frames", type=int, default=5, help="radar frames to simulate")
    parser.add_argument("--period", type=float, default=0.1, help="radar frame period (s)")
    parser.add_argument("--device", default="gpu", choices=["auto", "gpu", "cpu"])
    parser.add_argument("--density", type=float, default=0.25, help="ray density in rays per wavelength")
    parser.add_argument("--timeout", type=float, default=10.0, help="seconds to wait for the first pose message")
    args = parser.parse_args()

    source = GzTransportPoseSource("highway")
    scene = GazeboScene(WORLD, pose_source=source)
    for name in TARGETS:
        scene.add_target(name, permittivity="PEC")
    scene.set_radar_mount("ego", offset_location=RADAR_OFFSET)

    tx, rx = common.make_radar_config(WAVEFORM)
    sensor = GazeboRadarSensor(
        tx, rx, scene, frame_period=args.period, device=args.device, density=args.density
    )
    sensor.attach()  # subscribes to the pose topic

    deadline = time.monotonic() + args.timeout
    while source.stamp is None:
        if time.monotonic() > deadline:
            raise SystemExit(f"No message on {source.topic}. Is 'gz sim -r worlds/highway.sdf' running?")
        time.sleep(0.05)
    # Start at the next frame boundary after the sim time we joined at.
    sensor.next_frame_time = np.ceil(source.stamp / args.period) * args.period
    # A first capture gives the finite differences a previous state.
    scene.capture(source.stamp)
    print(f"Connected at sim time {source.stamp:.2f} s")

    print(f"\n{'t (s)':>7} {'ego x (m)':>9} " + " ".join(f"{n + ' R/v':>14}" for n in TARGETS))
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)  # skipped frames are expected here
        while len(sensor.frames) < args.frames:
            frame = sensor.poll()
            if frame is None:
                time.sleep(0.002)
                continue
            truth = common.ground_truth(scene, frame["snapshot"])
            cells = " ".join(f"{rng:6.1f}/{vel:+6.1f}  " for _, rng, vel in truth)
            print(f"{frame['time']:7.2f} {frame['snapshot']['radar'][0][0]:9.2f} {cells}")

    common.OUT_DIR.mkdir(exist_ok=True)
    last = sensor.frames[-1]
    common.save_plot(
        common.range_doppler(last["baseband"]), f"Live, t = {last['time']:.2f} s",
        common.OUT_DIR / "live_rd.png", waveform=WAVEFORM, max_range=100.0,
        markers=common.ground_truth(scene, last["snapshot"]),
    )
    print(f"\nSaved {common.OUT_DIR / 'live_rd.png'}")


if __name__ == "__main__":
    main()
