"""Replay poses recorded by the ROS 2 patrol observer in the MuJoCo viewer."""

import argparse
from collections import defaultdict
from pathlib import Path
from time import monotonic, sleep

import mujoco
import numpy as np

from stage2.motion import OfficeSimulation


def read_tracks(log_path):
    tracks = defaultdict(dict)
    with log_path.open() as log:
        for line in log:
            if line.startswith("POSE "):
                _, name, timestamp, x, y, yaw = line.split()
                tracks[name][float(timestamp)] = (
                    float(x), float(y), float(yaw))
    if not tracks:
        raise ValueError(f"No robot poses in {log_path}")
    return {
        name: np.array([(t, *pose) for t, pose in sorted(samples.items())])
        for name, samples in tracks.items()
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path, help="MJCF scene used for the run")
    parser.add_argument(
        "log", type=Path, help="Patrol log recorded with --record-poses")
    parser.add_argument("--speed", type=float, default=4.0,
                        help="Playback speed multiplier")
    parser.add_argument("--follow", metavar="ROBOT",
                        help="Follow this robot with the camera")
    args = parser.parse_args()
    if not np.isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed must be positive and finite")

    tracks = read_tracks(args.log)
    if args.follow and args.follow not in tracks:
        parser.error(f"robot {args.follow!r} is missing from the log")
    sim = OfficeSimulation(args.scene, tuple(tracks))
    joints = {
        name: tuple(sim.data.joint(
            f"{name}_{axis}").qpos for axis in ("x", "y", "yaw"))
        for name in tracks
    }
    origins = {name: sim.pose(name) for name in tracks}
    # Interpolate yaw across the angle wrap at -pi/pi.
    for track in tracks.values():
        track[:, 3] = np.unwrap(track[:, 3])
    start = min(track[0, 0] for track in tracks.values())
    end = max(track[-1, 0] for track in tracks.values())
    print(f"Replaying {end - start:.1f} simulated seconds at {args.speed:g}x.")

    from mujoco import viewer

    with viewer.launch_passive(sim.model, sim.data) as window:
        with window.lock():
            positions = np.concatenate([track[:, 1:3]
                                       for track in tracks.values()])
            bounds_min, bounds_max = positions.min(
                axis=0), positions.max(axis=0)
            window.cam.lookat[:2] = (bounds_min + bounds_max) / 2
            window.cam.lookat[2] = 0
            window.cam.distance = float(
                max(10, np.linalg.norm(bounds_max - bounds_min) * 1.4))
            if args.follow:
                window.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
                window.cam.trackbodyid = sim.model.body(args.follow).id
                window.cam.distance = 9
            window.cam.azimuth = 90
            window.cam.elevation = -82
        playback_start = monotonic()
        while window.is_running():
            timestamp = min(
                start + (monotonic() - playback_start) * args.speed, end)
            with window.lock():
                for name, track in tracks.items():
                    x, y, yaw = (np.interp(timestamp, track[:, 0], track[:, i])
                                 for i in (1, 2, 3))
                    joint_x, joint_y, joint_yaw = joints[name]
                    joint_x[0] = x - origins[name].x
                    joint_y[0] = y - origins[name].y
                    joint_yaw[0] = yaw
                sim.data.time = timestamp - start
                mujoco.mj_forward(sim.model, sim.data)
            window.sync()
            sleep(1 / 60)


if __name__ == "__main__":
    main()
