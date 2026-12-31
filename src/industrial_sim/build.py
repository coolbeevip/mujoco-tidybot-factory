"""Generate an offline MJCF and its resolved, backend-independent station registry."""

import hashlib
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

from . import hall, stations, lines, layout, finishes, robot
from .builder import Builder, elem, fmt

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "scenes/mujoco/scene.xml"
VARIANTS = (
    "factory_default",
    "factory_clean",
    "factory_realistic",
    "factory_randomized",
    "workcell_minimal",
    "warehouse",
)
QUALITIES = ("low", "balanced", "high")


def configuration(scene, quality, seed):
    if scene not in VARIANTS or quality not in QUALITIES:
        raise ValueError((scene, quality))
    cfg = json.loads((ROOT / "configs/factory.json").read_text())
    cfg.update(
        scene=scene,
        quality=quality,
        seed=seed,
        palette=json.loads((ROOT / "configs/materials.json").read_text()),
    )
    zones = cfg["stations"]
    if scene == "factory_clean":
        cfg["stations"] = {k: v for k, v in zones.items() if v[0] not in ("cart", "mill")}
    if scene == "workcell_minimal":
        cfg["stations"] = {k: zones[k] for k in ("B01", "C02")}
    if scene == "warehouse":
        cfg["stations"] = {
            k: v for k, v in zones.items() if v[0] in ("rack", "cart", "reject", "charger")
        }
    if scene == "factory_realistic":
        cfg["lights"]["window_watts"] *= 1.28
    if scene == "factory_randomized":
        rng = np.random.default_rng(seed)
        for key in ("A03", "E03"):
            zones[key][1] += rng.uniform(-0.09, 0.09)
            zones[key][2] += rng.uniform(-0.09, 0.09)
        cfg["lights"]["ceiling_watts"] *= rng.uniform(0.83, 1.12)
        cfg["palette"]["blue"][0] = rng.choice(["2362bc", "247985", "1b468f"])
        cfg["lateral_m"] = rng.uniform(-0.034, 0.034, 4).tolist()
    return cfg


def camera(node, name, eye, target, fovy):
    forward = np.subtract(target, eye, dtype=float)
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1]) if np.any(forward[:2]) else np.array([1.0, 0, 0])
    right /= np.linalg.norm(right)
    elem(node, "camera", name=name, pos=eye, xyaxes=[*right, *np.cross(right, forward)], fovy=fovy)


def environment(root, cfg):
    world = root.find("worldbody")
    quality = cfg["quality"]
    root.find("option").set("timestep", fmt(cfg["timestep"]))
    elem(root, "statistic", center=[0, 0, 1], extent=12)
    visual = elem(root, "visual")
    elem(visual, "global", offwidth=1920, offheight=1080, azimuth=111, elevation=-29)
    elem(
        visual,
        "quality",
        shadowsize=dict(low=512, balanced=4096, high=4096)[quality],
        offsamples=dict(low=0, balanced=2, high=4)[quality],
    )
    elem(visual, "rgba", haze=[0.32, 0.37, 0.42, 1])
    elem(
        root.find("asset"),
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1=".40 .51 .62",
        rgb2=".17 .22 .29",
        width=64,
        height=384,
    )
    near, far = cfg["clip"]
    elem(visual, "map", znear=near / 12, zfar=far / 12, shadowscale=1.1)
    elem(visual, "headlight", ambient=[0.38, 0.385, 0.395], diffuse=[0.2] * 3, specular=[0.04] * 3)
    elem(
        world,
        "light",
        name="sky",
        type="spot",
        pos=[-3.8, -3.3, 4.23],
        dir=[0.5, 0.36, -1],
        cutoff=59,
        exponent=0.5,
        attenuation=[1, 0, 0],
        diffuse=[0.36, 0.355, 0.34],
        specular=[0.28] * 3,
        castshadow=quality != "low",
    )
    elem(
        world,
        "light",
        name="ceiling",
        type="directional",
        pos=[3, 1, 5],
        dir=[-0.7, -0.5, -1],
        diffuse=np.array([0.37, 0.39, 0.42]) * cfg["lights"]["ceiling_watts"] / 152,
        specular=[0.19] * 3,
        castshadow=False,
    )
    for name, (eye, target, angle) in cfg["shots"].items():
        if name == "robot_follow":
            node = world.find(".//body[@name='base_link']")

            def local(p):
                return [-0.9 - p[0], -1 - p[1], p[2]]

            camera(node, name, local(eye), local(target), angle)
        else:
            camera(world, name, eye, target, angle)


def assemble(cfg, registry):
    root = robot.robot_xml()
    root.set("model", "Precision parts factory")
    quality = cfg["quality"]
    finishes.install(root, cfg)
    environment(root, cfg)
    if cfg["scene"] == "workcell_minimal":
        s = Builder(root, "R01", quality=quality)
        s.box(
            (0, 0, -0.08),
            (*cfg["size"][:2], 0.16),
            "concrete",
            "floor",
            collide=True,
            friction=[0.84, 0.004, 0.0001],
        )
    else:
        hall.hall(root, cfg, quality)
    badge = Builder(root, "mark", node=root.find(".//body[@name='base_link']"))
    badge.label("TidyBot", (0.052, 0.2308, 0.246), 0.116, 0.026, yaw=math.pi)
    labels = dict(badge.shared["labels"])
    for key, (kind, x, y, deg, w, d, h) in cfg["stations"].items():
        s = Builder(root, key, [x, y, 0], math.radians(deg), quality)
        if kind == "line":
            lines.build(s, w, d, h)
            s.box((w / 2 - 0.114, 0, 0.169), (0.009, 0.176, 0.063), "steel")
            s.label(key, (w / 2 - 0.108, 0, 0.169), 0.133, 0.046, yaw=math.pi / 2)
            elem(s.node, "camera", name=key + "_camera", pos=[-w / 2 + 0.885, 0, h + 0.468], fovy=61)
        elif kind == "rack":
            hall.rack(s, cfg["seed"])
        elif kind in ("cart", "reject"):
            getattr(hall, kind)(s)
        elif kind == "mill":
            stations.cnc(s, simple=True)
        else:
            getattr(stations, kind)(s)
            if kind == "inspection":
                elem(s.node, "camera", name=key + "_camera", pos=[0, -0.145, 1.42], fovy=45)
        labels.update(s.shared["labels"])
        px, py, yaw = registry[key]["dock"]
        hall.dock(Builder(root, "bay" + key, quality=quality), [px, py], yaw)
    if "lateral_m" in cfg:
        for zone, row in registry.items():
            for name, record in row.get("parts", {}).items():
                if name.endswith(("01", "02")):
                    body = root.find(f"worldbody/body[@name='{name}']")
                    body.set("pos", fmt(record["world_position_m"]))
    for cam in root.find("worldbody").iter("camera"):
        if cam.get("name") not in ("base", "wrist"):
            cam.set("resolution", fmt(cfg["resolution"]))
    finishes.nameplates(root, labels)
    return root, labels


def generate(scene="factory_default", quality="balanced", seed=42, output_path=SCENE):
    path = Path(output_path).resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    cfg = configuration(scene, quality, seed)
    check = layout.check(cfg)
    if not check["ok"]:
        raise ValueError(check["failures"])
    registry = layout.registry(cfg)
    root, labels = assemble(cfg, registry)
    ET.indent(root)
    tree = ET.ElementTree(root)
    tree.write(path, encoding="unicode")
    model = mj.MjModel.from_xml_path(str(path))
    keys = elem(root, "keyframe")
    for name in ("line", "charging", "aisle", "bench", "extended", "stowed"):
        qpos, ctrl = robot.pose(model, name, registry)
        elem(keys, "key", name=name, qpos=qpos, ctrl=ctrl)
    ET.indent(root)
    tree.write(path, encoding="unicode")
    mj.MjModel.from_xml_path(str(path))
    metadata = dict(config=cfg, labels=labels, xml_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    path.with_suffix(".json").write_text(json.dumps(metadata, indent=2) + "\n")
    if path == SCENE:
        defs = ROOT / "scenes/definitions"
        defs.mkdir(parents=True, exist_ok=True)
        for name, obj in (("stations", registry), ("access", check)):
            (defs / (name + ".json")).write_text(json.dumps(obj, indent=2) + "\n")
    return path
