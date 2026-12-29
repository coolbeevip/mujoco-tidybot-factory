"""Station-local, right-handed, SI geometry. The MJCF is the canonical assembly."""

import xml.etree.ElementTree as ET
from math import sin, cos
import numpy as np


def fmt(value):
    if isinstance(value, str):
        return value
    if isinstance(value, (bool, np.bool_)):
        return str(value).lower()
    if np.isscalar(value):
        return f"{value:.10g}"
    return " ".join(fmt(x) for x in value)


def elem(parent, tag, **kw):
    return ET.SubElement(parent, tag, {k: fmt(v) for k, v in kw.items() if v is not None})


def xyz(origin, yaw, p):
    x, y, z = p
    return np.array(origin) + [x * cos(yaw) - y * sin(yaw), x * sin(yaw) + y * cos(yaw), z]


class Builder:
    def __init__(
        self, root, station_id, pos=(0, 0, 0), yaw=0, quality="balanced", *, node=None, shared=None
    ):
        self.root, self.id, self.quality = root, station_id, quality
        self.origin, self.yaw = pos, yaw
        self.shared = shared if shared is not None else {"count": 0, "labels": {}}
        self.node = (
            node
            if node is not None
            else elem(root.find("worldbody"), "body", name=station_id, pos=pos, euler=[0, 0, yaw])
        )

    def name(self, suffix):
        if not suffix:
            self.shared["count"] += 1
            suffix = f"g{self.shared['count']:05d}"
        return suffix if suffix.startswith(self.id + "_") else self.id + "_" + suffix

    def body(self, name, pos=(0, 0, 0), yaw=0):
        node = elem(self.node, "body", name=self.name(name), pos=pos, euler=[0, 0, yaw])
        return Builder(
            self.root,
            self.id,
            xyz(self.origin, self.yaw, pos),
            self.yaw + yaw,
            self.quality,
            node=node,
            shared=self.shared,
        )

    def free(self, name, pos, yaw=0):
        pos, yaw = xyz(self.origin, self.yaw, pos), self.yaw + yaw
        node = elem(
            self.root.find("worldbody"), "body", name=self.name(name), pos=pos, euler=[0, 0, yaw]
        )
        elem(node, "freejoint", name=self.name(name) + "_free")
        return Builder(self.root, self.id, pos, yaw, self.quality, node=node, shared=self.shared)

    def _geom(self, kind, pos, size, mat, name, collide=False, euler=(0, 0, 0), detail=1, **kw):
        attrs = dict(
            name=self.name(name),
            type=kind,
            pos=pos,
            size=size,
            material=mat,
            euler=euler,
            contype=int(collide),
            conaffinity=int(collide),
            group=0 if collide else 2,
        )
        if not collide:
            attrs["mass"] = 0
        attrs.update(kw)
        if any(k in attrs for k in ("fromto", "quat", "axisangle", "xyaxes", "zaxis")):
            attrs.pop("euler", None)
        if "fromto" in attrs:
            attrs.pop("pos", None)
        parent = (
            ET.Element("discard")
            if self.quality == "low" and detail > 1 and not collide
            else self.node
        )
        return elem(parent, "geom", **attrs)

    def box(self, pos, size, mat, name=None, **kw):
        return self._geom("box", pos, np.array(size) * 0.5, mat, name, **kw)

    def cyl(self, pos, radius, length, mat, name=None, **kw):
        return self._geom("cylinder", pos, [radius, length * 0.5], mat, name, **kw)

    def ball(self, pos, radius, mat, name=None, **kw):
        return self._geom("sphere", pos, [radius], mat, name, **kw)

    def rod(self, p1, p2, radius, mat, name=None, **kw):
        return self._geom("cylinder", None, [radius], mat, name, fromto=[*p1, *p2], **kw)

    def label(self, text, pos, width, height, mat="ink", yaw=0, detail=1):
        if self.quality == "low" and detail > 1:
            return
        name = self.name(None)
        self.shared["labels"][name] = dict(text=str(text), width=width, height=height, mat=mat)
        # Rasterized front face for the native view. Both renderers use the same UV texture.
        return self.box(pos, (width, 0.001, height), mat, name, euler=(0, 0, yaw))


def station(root, station_id, pos=(0, 0, 0), yaw=0, quality="balanced"):
    return Builder(root, station_id, pos, yaw, quality)
