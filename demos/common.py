"""Shared radar configuration, Gazebo helpers and plotting for the demos."""

import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

PROJECT = Path(__file__).resolve().parent.parent
OUT_DIR = PROJECT / "out"
WORLDS = PROJECT / "worlds"

# The compiled RadarSimPy module lives in the project folder as radarsimpy/
# (see scripts/setup_radarsimpy.py), so put the project folder on the path.
sys.path.insert(0, str(PROJECT))

# The worlds find their meshes as model://models/<file>.stl.
_resource = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
if str(PROJECT / "assets") not in _resource.split(os.pathsep):
    os.environ["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(
        p for p in (str(PROJECT / "assets"), _resource) if p
    )

# 77 GHz FMCW: 1 GHz sweep (0.15 m range bins), 75 m max range,
# 128 chirps at 60 us (about +/-16 m/s unambiguous velocity).
FC = 77e9
BANDWIDTH = 1e9
CHIRP_TIME = 50e-6
PRP = 60e-6
PULSES = 128
FS = 10e6
WAVEFORM = {
    "fc": FC, "bandwidth": BANDWIDTH, "chirp_time": CHIRP_TIME,
    "prp": PRP, "pulses": PULSES, "fs": FS,
}


def make_radar_config(waveform=None):
    """
    Transmitter and receiver: 1 Tx, 4 Rx at half-wavelength spacing

    :param dict waveform: FMCW parameters, keys as in ``WAVEFORM`` (the default)
    """
    from radarsimpy import Receiver, Transmitter

    w = waveform or WAVEFORM
    wavelength = 3e8 / w["fc"]
    tx = Transmitter(
        f=[w["fc"] - w["bandwidth"] / 2, w["fc"] + w["bandwidth"] / 2],
        t=w["chirp_time"],
        tx_power=15,
        prp=w["prp"],
        pulses=w["pulses"],
        channels=[{"location": (0, 0, 0)}],
    )
    rx = Receiver(
        fs=w["fs"],
        noise_figure=8,
        rf_gain=20,
        load_resistor=500,
        baseband_gain=30,
        channels=[{"location": (0, wavelength / 2 * idx, 0)} for idx in range(4)],
    )
    return tx, rx


def require_radarsimpy():
    """Stop unless the RadarSimPy module has been set up in the project"""
    if not (PROJECT / "radarsimpy" / "__init__.py").is_file():
        raise SystemExit(
            f"No RadarSimPy module in {PROJECT}. Set it up first:\n"
            "  uv run python scripts/setup_radarsimpy.py /path/to/radarsimpy"
        )


def require_gazebo():
    """The gz.sim module, or stop with installation hints"""
    from radarsimpy.gazebo_kit import import_gz_module

    try:
        return import_gz_module("sim")
    except ImportError as err:
        raise SystemExit(
            f"{err}\nSee 'Install Gazebo Jetty' in the README. The project's .venv "
            "must be created with --system-site-packages."
        ) from err


def make_fixture(world):
    """A gz.sim TestFixture for a world file; register callbacks, then finalize()"""
    gz_sim = require_gazebo()
    return gz_sim.TestFixture(str(world))


def run_until(fixture, done, owner, chunk=10, max_iterations=1_000_000):
    """
    Step a finalized fixture's server ``chunk`` iterations at a time until ``done()``

    ``owner`` is the attached sensor or recorder: errors inside Gazebo's
    callbacks are stored on it and raised here by ``owner.check()``.
    """
    server = fixture.server()
    iterations = 0
    while not done():
        if iterations >= max_iterations:
            raise RuntimeError("The simulation did not reach the end condition.")
        server.run(True, chunk, False)
        owner.check()
        iterations += chunk


def launch_gui():
    """
    Start the Gazebo GUI as a separate process; it shows the in-process server.
    Returns the process, or None if 'gz' is not on PATH.
    """
    if shutil.which("gz") is None:
        print("'gz' is not on PATH; cannot start the GUI.")
        return None
    return subprocess.Popen(["gz", "sim", "-g"], env=os.environ.copy())


def ground_truth(scene, snapshot):
    """
    Range (m) and radial velocity (m/s, + receding) of each target's point
    nearest to the radar, from the snapshot the frame was simulated with
    """
    from scipy.spatial.transform import Rotation

    radar_location, _, radar_velocity, _ = snapshot["radar"]
    truth = []
    for entry, (location, quat, velocity, omega) in zip(scene.targets, snapshot["targets"]):
        offsets = Rotation.from_quat(quat).apply(entry["model"]["points"])
        relative = location + offsets - radar_location
        nearest = int(np.argmin(np.linalg.norm(relative, axis=1)))
        rng = float(np.linalg.norm(relative[nearest]))
        point_velocity = velocity + np.cross(omega, offsets[nearest])
        radial = float(np.dot(point_velocity - radar_velocity, relative[nearest] / rng))
        truth.append((entry["path"], rng, radial))
    return truth


def range_doppler(baseband):
    """Range-Doppler map (dB) of the first frame, summed non-coherently over Rx"""
    from radarsimpy.processing import range_doppler_fft

    rwin = np.hanning(baseband.shape[2])
    dwin = np.hanning(baseband.shape[1])
    rd = range_doppler_fft(baseband, rwin=rwin, dwin=dwin)
    # Put zero Doppler in the middle so it lines up with the velocity axis.
    rd = np.fft.fftshift(rd, axes=1)
    return 20 * np.log10(np.sum(np.abs(rd), axis=0) + 1e-12)


def axes(n_pulses, n_samples, waveform=None):
    """Range (m) and radial velocity (m/s, positive = receding) axes of the range-Doppler map"""
    w = waveform or WAVEFORM
    c = 3e8
    range_axis = (
        np.arange(n_samples) * c * w["fs"] * w["chirp_time"] / (2 * w["bandwidth"] * n_samples)
    )
    wavelength = c / w["fc"]
    velocity_axis = np.linspace(
        -wavelength / (4 * w["prp"]), wavelength / (4 * w["prp"]), n_pulses, endpoint=False
    )
    return range_axis, velocity_axis


def peak(rd_db, waveform=None):
    """Range (m) and radial velocity (m/s) of the strongest cell"""
    n_pulses, n_samples = rd_db.shape
    range_axis, velocity_axis = axes(n_pulses, n_samples, waveform)
    d_idx, r_idx = np.unravel_index(np.argmax(rd_db), rd_db.shape)
    return float(range_axis[r_idx]), float(velocity_axis[d_idx])


def save_plot(rd_db, title, path, waveform=None, max_range=40.0, markers=None):
    """
    Save the range-Doppler map as a PNG

    :param markers: Optional ``[(label, range_m, velocity_m_s), ...]`` drawn
        as ground-truth markers
    """
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    n_pulses, n_samples = rd_db.shape
    range_axis, velocity_axis = axes(n_pulses, n_samples, waveform)
    fig, ax = plt.subplots(figsize=(7, 4.5))
    mesh = ax.pcolormesh(
        range_axis, velocity_axis, rd_db, vmin=rd_db.max() - 60, vmax=rd_db.max(), shading="auto"
    )
    for label, rng, vel in markers or ():
        ax.plot(rng, vel, marker="o", markersize=12, markerfacecolor="none",
                markeredgecolor="white", markeredgewidth=1.2)
        ax.annotate(label, (rng, vel), xytext=(8, 8), textcoords="offset points",
                    color="white", fontsize=8)
    ax.set_xlim(0, max_range)
    ax.set_xlabel("Range (m)")
    ax.set_ylabel("Radial velocity (m/s, + receding)")
    ax.set_title(title)
    fig.colorbar(mesh, label="dB")
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)
