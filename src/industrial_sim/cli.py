"""Run a synchronous factory session, record JSONL states, or replay without physics."""

import argparse
import copy
import hashlib
import json
import queue
import time
from contextlib import contextmanager, nullcontext
from pathlib import Path

import mujoco as mj
import numpy as np

from .runtime import Factory


ROOT = Path(__file__).resolve().parents[2]
KEYS = """Focus the viewer to operate the equipment.
1/2  select B01/B02    B  start/stop    -/+  change speed    G  raise/lower blade
F    feed one blank    A  auto-feed     D  CNC door          T  next robot pose
R    reset             P  pause         V  next view         J/K  previous/next view
I    report status     Q  quit"""


def _name(m, kind, i):
    return mj.mj_id2name(m, kind, i)


class Session:
    """Keep viewer callbacks and equipment updates on separate sides of a queue."""

    def __init__(self, env, camera, replay=False):
        self.env = env
        self.replay = replay
        self.paused = False
        self.done = False
        self.mode = "interactive"
        self.keys = queue.SimpleQueue()
        self.selected = next(iter(env.lines.ids), None)
        self.speed = dict.fromkeys(env.lines.ids, .10)
        self.views = [_name(env.model, mj.mjtObj.mjOBJ_CAMERA, i)
                      for i in range(env.model.ncam)] + ["free"]
        self.camera = camera
        if camera not in self.views:
            raise ValueError("Available cameras: " + ", ".join(self.views))

    def status(self):
        state = self.env.lines.state()
        print(f"t={self.env.data.time:.3f}s  pose={self.env.key}  view={self.camera}  "
              f"selected={self.selected}  door_open={self.env.door_open}  {state}", flush=True)

    def handle(self, key):
        env = self.env
        if key == "Q":
            self.done = True
        elif key == "P":
            self.paused = not self.paused
            print("Paused" if self.paused else "Resumed", flush=True)
        elif key in ("V", "J", "K"):
            index = self.views.index(self.camera) + (-1 if key == "J" else 1)
            self.camera = self.views[index % len(self.views)]
            print("Camera", self.camera, flush=True)
        elif key == "I":
            self.status()
        elif self.replay:
            return
        elif key in ("T", "R"):
            index = (env.model.key(env.key).id + (key == "T")) % env.model.nkey
            env.reset(_name(env.model, mj.mjtObj.mjOBJ_KEY, index))
            self.status()
        elif key == "D" and env.has_door:
            env.door(not env.door_open)
            self.status()
        elif key in ("1", "2") and "B0" + key in env.lines.ids:
            self.selected = "B0" + key
            self.status()
        elif self.selected:
            zone = self.selected
            lines = env.lines
            state = lines.state()[zone]
            if key == "B":
                lines.set_speed(zone, 0 if state["speed"] else self.speed[zone])
            elif key in ("=", "+", "-"):
                delta = -.025 if key == "-" else .025
                self.speed[zone] = float(np.clip(self.speed[zone] + delta, .025, .30))
                if state["speed"]:
                    lines.set_speed(zone, self.speed[zone])
                print(f"{zone} speed setting {self.speed[zone]:.3f} m/s")
            elif key == "G":
                lines.set_gate(zone, not state["gate"])
            elif key == "F":
                if not lines.feed(zone):
                    print("Feed blocked or magazine empty")
            elif key == "A":
                lines.set_auto(zone, not state["auto"])
            else:
                return
            self.status()

    def demo(self, elapsed):
        """Give the arrival sensor and gate time to react before stopping each belt."""
        if elapsed == 0:
            for zone in self.env.lines.ids:
                self.env.lines.set_speed(zone, .10)
                self.env.lines.set_auto(zone, True)
            if self.env.has_door:
                self.env.door(True)
        elif elapsed >= 2 and self.mode == "interactive":
            for zone in self.env.lines.ids:
                self.env.lines.set_speed(zone, 0.)
            self.mode = "stopped"
        elif elapsed >= 4 and self.mode == "stopped":
            if self.env.has_door:
                self.env.door(False)
            self.mode = "closing"


@contextmanager
def _viewer(session):
    from mujoco import viewer

    # Passive GUI handles can write display controls and perturbations. Neither
    # the model nor the data shared with this window are used for integration.
    env = session.env
    model = copy.copy(env.model)
    data = mj.MjData(model)
    mj.mj_copyData(data, model, env.data)

    def callback(code):
        if 32 <= code < 127:
            session.keys.put(chr(code).upper())

    print(KEYS if not session.replay else "Replay: V/J/K views, P pause, I status, Q quit", flush=True)
    with viewer.launch_passive(model, data, key_callback=callback,
                               show_left_ui=False, show_right_ui=False) as window:
        last_view = None

        def present():
            nonlocal last_view
            if not window.is_running():
                session.done = True
                return
            with window.lock():
                model.geom_matid[:] = env.model.geom_matid
                model.geom_quat[:] = env.model.geom_quat
                mj.mj_copyData(data, model, env.data)
                if last_view != session.camera:
                    last_view = session.camera
                    if last_view == "free":
                        mj.mjv_defaultFreeCamera(model, window.cam)
                    else:
                        window.cam.type = mj.mjtCamera.mjCAMERA_FIXED
                        window.cam.fixedcamid = model.camera(last_view).id
                    window.opt.geomgroup[4] = int(last_view not in ("factory_overview", "factory_top"))
                    window.opt.sitegroup[:] = 0
            window.sync()

        yield present


def _frames(path):
    if path:
        with path.open(encoding="utf-8") as stream:
            for line in stream:
                yield json.loads(line)


def recorded_config(xml, fingerprint):
    """Only attribute a build seed when the sidecar identifies this exact XML."""
    sidecar = xml.with_suffix(".json")
    unknown = dict(scene=None, quality=None, seed=None)
    if not sidecar.exists():
        return unknown
    metadata = json.loads(sidecar.read_text(encoding="utf-8"))
    if not metadata.get("xml_sha256"):
        return unknown
    if metadata["xml_sha256"] != fingerprint:
        raise ValueError(f"Build metadata does not match XML: {sidecar}")
    return {key: metadata["config"][key] for key in unknown}


def run(args):
    frames = _frames(args.replay)
    frame = next(frames, None)
    if args.replay and not frame:
        raise ValueError("Empty trajectory")
    config = frame["config"] if frame else dict(scene=args.scene, quality=args.quality, seed=args.seed)
    xml = args.xml
    if xml is None:
        if frame and any(config.get(key) is None for key in ("scene", "quality", "seed")):
            raise ValueError("Unknown build configuration. Replay with --xml and the original XML.")
        from .build import generate

        xml = ROOT / "scenes" / "mujoco" / "interactive.xml"
        generate(config["scene"], config["quality"], config["seed"], xml)
    fingerprint = hashlib.sha256(xml.read_bytes()).hexdigest()
    if args.xml is not None and args.record:
        config = recorded_config(xml, fingerprint)
    if frame and fingerprint != frame["xml_sha256"]:
        raise ValueError("The recorded scene differs from the loaded XML. Use --xml with the original file.")
    env = Factory(xml, args.key)
    session = Session(env, args.camera, replay=bool(frame))
    dt = env.model.opt.timestep
    period = max(1, round(.032 / dt))
    steps = 0
    duration = args.duration
    if duration is None and args.headless and not args.replay:
        duration = 8.
    if args.record:
        args.record.parent.mkdir(exist_ok=True, parents=True)
    display = nullcontext(None) if args.headless else _viewer(session)
    writer = args.record.open("w", encoding="utf-8") if args.record else nullcontext(None)
    with display as present, writer as output:
        while not session.done:
            start = time.monotonic()
            while not session.keys.empty():
                session.handle(session.keys.get_nowait())
            if session.done:
                break
            if session.paused:
                present()
                time.sleep(.02)
                continue
            if frame is not None:
                env.restore(frame)
                elapsed = frame["elapsed"]
            else:
                elapsed = steps * dt
                if args.demo:
                    session.demo(elapsed)
            if output:
                snapshot = env.snapshot()
                snapshot.update(config=config, xml_sha256=fingerprint, elapsed=elapsed)
                output.write(json.dumps(snapshot, allow_nan=False) + "\n")
            if present:
                present()
            if duration is not None and elapsed >= duration - dt/2:
                break
            if frame is not None:
                frame = next(frames, None)
                if frame is None:
                    break
                wait = frame["elapsed"] - elapsed
            else:
                n = period if duration is None else min(period, round(duration/dt) - steps)
                if n <= 0:
                    break
                env.step(n)
                steps += n
                wait = n * dt
            if present:
                time.sleep(max(0., start + wait - time.monotonic()))
    session.status()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", default="factory_default")
    parser.add_argument("--quality", choices=("low", "balanced", "high"), default="balanced")
    parser.add_argument("--seed", type=int, default=42, help="Generation seed, ignored with --xml")
    parser.add_argument("--xml", type=Path, help="load an existing XML instead of generating a scene")
    parser.add_argument("--key", default="line", help="initial static pose")
    parser.add_argument("--camera", default="robot_hero")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--duration", type=float, help="stop after this many simulation seconds")
    parser.add_argument("--demo", action="store_true", help="start both belts and cycle the CNC door")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--record", type=Path, help="save time-stamped state frames as JSONL")
    mode.add_argument("--replay", type=Path, help="reconstruct a saved trajectory without integrating")
    args = parser.parse_args()
    if args.duration is not None and (not np.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be positive and finite")
    try:
        run(args)
    except KeyboardInterrupt:
        print("Session interrupted.")


if __name__ == "__main__":
    main()
