"""Render a silent 32-second factory tour from a single continuous simulation."""

import argparse
import json
import shutil
import subprocess
from pathlib import Path

import mujoco as mj
import numpy as np
from industrial_sim.build import ROOT, SCENE
from industrial_sim.runtime import Factory
from industrial_sim.cameras import options


def tracking(eye, target, angle, end, end_target, end_angle, t):
    def mix(a, b):
        return np.asarray(a) * (1 - t) + np.asarray(b) * t

    return mix(eye, end), mix(target, end_target), mix(angle, end_angle)


def take(shots, sec):
    for start, stop, first, last in [
        (0, 5, shots["factory_entrance"], shots["factory_eye_level"]),
        (
            5,
            12,
            [[-3.9, -2.05, 1.29], [-3.67, -1, 0.68], 46],
            [[-1.02, -2.14, 1.16], [-1.90, -1, 0.65], 43],
        ),
        (12, 17, shots["cnc_machine"], [[-2.53, 0.44, 1.47], [-3.25, 2.54, 1.30], 53]),
        (17, 22, [[-0.35, -3.25, 1.31], [-1.3, -1, 0.73], 50], shots["robot_hero"]),
        (25, 32, [[1.2, -4.21, 2.9], [-1.24, -0.77, 0.58], 58], shots["factory_overview"]),
    ]:
        if start <= sec < stop:
            t = (sec - start) / (stop - start)
            return tracking(*first, *last, t * t * (3 - 2 * t))
    return None


def render(args):
    shots = json.loads(SCENE.with_suffix(".json").read_text())["config"]["shots"]
    env = Factory(SCENE)
    m, d = env.model, env.data
    view = m.camera("robot_hero").id
    w, h = map(int, args.resolution.split("x"))
    if not shutil.which("ffmpeg"):
        raise RuntimeError("Install ffmpeg to encode MP4")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    command = [
        "ffmpeg",
        "-hide_banner",
        "-loglevel",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pixel_format",
        "rgb24",
        "-s",
        f"{w}x{h}",
        "-framerate",
        str(args.fps),
        "-i",
        "-",
        "-an",
        "-vf",
        "format=yuv420p",
        "-c:v",
        "libx264",
        "-preset",
        "fast",
        "-crf",
        "18",
        "-movflags",
        "+faststart",
        str(args.output),
    ]
    steps = 0
    with (
        mj.Renderer(m, h, w, max_geom=m.ngeom + 200) as renderer,
        subprocess.Popen(command, stdin=subprocess.PIPE) as encoder,
    ):
        for frame in range(32 * args.fps):
            t = frame / args.fps
            target_steps = round(t / m.opt.timestep)
            if target_steps > steps:
                env.step(target_steps - steps)
            steps = target_steps
            if frame == 5 * args.fps:
                for zone in env.lines.ids:
                    env.lines.set_auto(zone, True)
                    env.lines.set_speed(zone, 0.1)
            if frame == 12 * args.fps:
                env.door(True)
            if frame == 16 * args.fps:
                env.door(False)
            if frame == 19 * args.fps:
                for zone in env.lines.ids:
                    env.lines.set_speed(zone, 0.0)
            shot = take(shots, t)
            cam = "wrist"
            if shot is not None:
                eye, target, fovy = shot
                forward = target - eye
                forward /= np.linalg.norm(forward)
                right = np.cross(forward, [0, 0, 1])
                right /= np.linalg.norm(right)
                d.cam_xpos[view] = eye
                d.cam_xmat[view] = np.column_stack(
                    [right, np.cross(right, forward), -forward]
                ).ravel()
                m.cam_fovy[view] = fovy
                cam = "robot_hero"
            renderer.update_scene(
                d, camera=cam, scene_option=options("factory_overview" if t >= 25 else cam)
            )
            encoder.stdin.write(renderer.render().tobytes())
            if frame % args.fps == 0:
                print(f"Frame {frame} at {d.time:.3f} s, contacts {d.ncon}", flush=True)
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("Video encoding failed")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--resolution", default="1280x720")
    p.add_argument("--fps", type=int, default=25)
    p.add_argument("--output", type=Path, default=ROOT / "outputs/factory.mp4")
    render(p.parse_args())
