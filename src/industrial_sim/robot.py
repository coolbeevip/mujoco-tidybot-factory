"""Stanford TidyBot adapter and static, elbow-up inspection configurations."""

from math import acos, asin, atan2, cos, hypot, pi, sin, sqrt
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
UPSTREAM = ROOT / "assets" / "stanford_tidybot" / "tidybot.xml"
PRESETS = ("line", "aisle", "bench", "charging", "stowed", "extended")
BASE = ("joint_x", "joint_y", "joint_th")
ARM = tuple(f"joint_{i}" for i in range(1, 8))


def robot_xml():
    """Load a fresh tree to compose at scenes/mujoco/scene.xml without editing upstream."""
    root = ET.parse(UPSTREAM).getroot()
    root.find("compiler").attrib.pop("meshdir")
    for mesh in root.findall("asset/mesh"):
        mesh.set("file", "../../assets/stanford_tidybot/assets/" + mesh.get("file"))
    options = root.findall("option")
    for option in options[1:]:
        options[0].attrib.update(option.attrib)
        root.remove(option)
    root.remove(root.find("keyframe"))
    for material in root.findall("asset/material"):
        material.set("name", "tidy_" + material.get("name"))
    for node in root.iter("geom"):
        if "material" in node.attrib:
            node.set("material", "tidy_" + node.get("material"))
    for body in root.iter("body"):
        for i, geom in enumerate(body.findall("geom")):
            geom.attrib.setdefault("name", f"tidy_{body.get('name').replace('/', '_')}_{i}")
    _rollers(root.find("worldbody/body[@name='base_link']"))
    return root


def _rollers(body):
    # Menagerie leaves 26.6 mm of visible clearance below the bumper. Inset
    # tires are static dressing for the planar chassis and add no wheel DOFs.
    for x in (-.159, .159):
        for side in (-1, 1):
            prefix = "tidy_" + ("front" if x > 0 else "rear") + ("_left" if side > 0 else "_right")
            for part, offset, radius, half_width, color in (
                ("tire", 0, .036, .021, ".032 .035 .038 1"),
                ("hub", .021, .021, .0016, ".24 .25 .27 1"),
            ):
                ET.SubElement(body, "geom", name=f"{prefix}_{part}", type="cylinder",
                              pos=f"{x} {side*(.167 + offset)} .036", xyaxes="1 0 0 0 0 1",
                              size=f"{radius} {half_width}", rgba=color, group="2",
                              contype="0", conaffinity="0", mass="0")


def _reach(distance, height, tilt):
    """Solve for the midpoint of the open pads' distal edges, in the base frame.

    With J3 at pi and J5 at zero the Gen3 reduces to a planar elbow. Segment
    lengths and the small transverse offset below come from tidybot.xml.
    Tilt is measured from the downward vertical toward the operating face.
    """
    upper, lower = .42076, .31436
    offset = .00135010
    tool = .10593 + .181525 + .02938539
    x = sqrt(distance**2 - offset**2) - tool * sin(tilt)
    z = height - .61981 + tool * cos(tilt)
    c = (x*x + z*z - upper**2 - lower**2) / (2*upper*lower)
    if abs(c) > 1:
        raise ValueError(f"Unreachable TidyBot inspection point at {distance:g} m, {height:g} m")
    elbow = acos(c)
    shoulder = atan2(x, z) - atan2(lower*sin(elbow), upper + lower*c)
    wrist = shoulder + elbow - pi + tilt
    return (asin(offset/distance), shoulder, pi, -elbow, 0, wrist, -pi/2)


def _preset(name, registry):
    if name not in PRESETS:
        raise ValueError(f"Unknown TidyBot preset {name!r}")
    if name in ("aisle", "stowed", "charging"):
        base = {"aisle": (0, 0, pi/2), "stowed": (0, -3, pi/2),
                "charging": (-5.6, -5.91, -pi/2)}[name]
        if name == "charging" and registry and "F01" in registry:
            base = registry["F01"]["dock"]
        key = "home" if name == "aisle" else "retract"
        original = ET.parse(UPSTREAM).find(f"keyframe/key[@name='{key}']")
        return base, np.fromstring(original.get("qpos"), sep=" ")[3:10]
    bench = name == "bench"
    base = (3.5, 2.82, pi/2) if bench else (-.9, -1, pi)
    target = (3.5, 3.52, .84) if bench else (-1.46, -1, .8102)
    zone = "C02" if bench else "B01"
    if registry and zone in registry:
        entry = registry[zone]
        base = entry["dock"]
        if bench:
            target = entry["operation_world_m"]
        else:
            part = entry["parts"]["B01_part_00"]
            x, y, z = part["world_position_m"]
            target = (x, y, z + part["size_m"][2]/2)
    distance = hypot(target[0] - base[0], target[1] - base[1])
    clearance, tilt = {"line": (.0198, .22), "extended": (.14, .92),
                       "bench": (.06, .75)}[name]
    return base, _reach(distance, target[2] + clearance, tilt)


def pose(model, name, registry=None):
    """Return full qpos and controls. Keep equipment and free bodies at qpos0."""
    base, arm = _preset(name, registry)
    qpos, ctrl = model.qpos0.copy(), np.zeros(model.nu)
    for axis, value in zip(BASE + ARM, (*base, *arm), strict=True):
        joint = model.joint(axis)
        if joint.limited[0] and not joint.range[0] <= value <= joint.range[1]:
            raise ValueError(f"{name}: {axis} exceeds joint range")
        qpos[joint.qposadr[0]] = value
    # Use only the existing servos. Counter the static load with a position
    # offset so the wrist stays at the calibrated height under gravity.
    data = mj.MjData(model)
    data.qpos[:] = qpos
    mj.mj_forward(model, data)
    for axis in BASE + ARM:
        joint, servo = model.joint(axis), model.actuator(axis)
        target = qpos[joint.qposadr[0]] + data.qfrc_bias[joint.dofadr[0]] / servo.gainprm[0]
        if servo.ctrllimited[0] and not servo.ctrlrange[0] <= target <= servo.ctrlrange[1]:
            raise ValueError(f"{name}: {axis} exceeds control range")
        ctrl[servo.id] = target
    return qpos, ctrl


def pad_tip(data):
    """Return the midpoint between the two distal contact edges in world metres."""
    pads = [data.geom(name) for name in ("left_pad1", "right_pad1")]
    return np.mean([pad.xpos + .009375 * pad.xmat.reshape(3, 3)[:, 2] for pad in pads], axis=0)
