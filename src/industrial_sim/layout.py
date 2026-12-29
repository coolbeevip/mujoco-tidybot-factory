"""Station frames, operating faces and a conservative planar access check."""

from collections import deque
from math import atan2, cos, hypot, pi, radians, sin
from pathlib import Path

import numpy as np

from . import parts
from .builder import xyz


# Metres. Use a circumscribed disc in transit and a swept square on final approach.
BASE_HALF = 0.28
TRANSIT_RADIUS = 2 ** 0.5 * BASE_HALF
PITCH = 0.05

_OPERATIONS = {
    "rack": ("Inventory", ["inspect", "retrieve"], (0, -0.30, 0.91), (1.9, 0.24, 0.32)),
    "cart": ("Kitting cart", ["pick", "place"], (0, -0.09, 0.904), (0.76, 0.34, 0.15)),
    "cnc": ("Machining", ["open", "load", "unload", "close"], (0.12, -0.695, 0.84),
            (0.084, 0.18, 0.05)),
    "mill": ("Machining row", ["observe"], (0.12, -0.94, 1.42), (0.89, 0.05, 0.91)),
    "assembly": ("Assembly", ["locate", "inspect"], (0, -0.18, 0.84), (0.12, 0.096, 0.081)),
    "inspection": ("Inspection", ["place", "inspect", "sort"], (0, -0.145, 0.80),
                   (0.119, 0.15, 0.08)),
    "charger": ("Charging", ["dock"], (0, -0.18, 0.145), (0.22, 0.01, 0.078)),
    "cabinet": ("Service", ["inspect"], (0, -0.30, 1.09), (0.45, 0.05, 0.5)),
    "reject": ("Sorting", ["place", "inspect"], (0.35, 0, 0.718), (0.57, 0.49, 0.27)),
}


def _world(row, local):
    _, x, y, degrees, *_ = row
    return xyz((x, y, 0), radians(degrees), local).round(8).tolist()


def _box(row, center, size):
    x, y, _ = _world(row, (*center, 0))
    return x, y, radians(row[3]), *size


def _corners(box):
    x, y, angle, w, d = box
    return [(x + a*w*cos(angle)/2 - b*d*sin(angle)/2,
             y + a*w*sin(angle)/2 + b*d*cos(angle)/2)
            for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]


def _footprints(row):
    kind, _, _, _, w, d, _ = row
    if kind == "charger":
        # Space between the outer guide rails is part of the docking recess.
        yield _box(row, (0, 0.08), (w, 0.34))
        yield _box(row, (0, -0.135), (0.445, 0.09))
        for side in (-1, 1):
            yield _box(row, (side * 0.426, -0.097), (0.15, 0.3))
        return
    if kind == "line":
        yield _box(row, (0, 0), (w, d + 0.18))
        yield _box(row, (-w/2 + 0.50, d/2 + 0.136), (0.54, 0.20))
    else:
        yield _box(row, (0, 0), (w, d))
    if kind == "cnc":
        yield _box(row, (-1.91, -0.56), (1.06, 0.056))


def _envelope(row, height):
    corners = np.array([p for box in _footprints(row) for p in _corners(box)])
    return [[*corners.min(0).round(8).tolist(), 0], [*corners.max(0).round(8).tolist(), height]]


def _line_parts(zone, row, offsets_y=None):
    width, depth, height = row[4:]
    offsets = [(width/2 - 0.21, 0), (0.20, 0), (-0.59, 0)]
    offsets.extend((-width/2 + 0.50 + dx, depth/2 + 0.136) for dx in (-0.108, 0.108))
    inventory = {}
    for index, (kind, xy) in enumerate(zip(parts.LOADOUT[zone], offsets, strict=True)):
        name = f"{zone}_part_{index:02}"
        meta = parts.describe(kind)
        local = [*xy, height + meta["size_m"][2]/2 + 0.0002]
        if offsets_y is not None and index in (1,2):
            local[1] += offsets_y[(0 if zone=="B01" else 2)+index-1]
        angle = radians(row[3])
        inventory[name] = dict(
            **meta, id=name, zone=zone, category="workpiece", movable=True,
            navigation_target=False, parent="world", joint=name + "_free",
            local_position_m=local, world_position_m=_world(row, local),
            world_quaternion_wxyz=[cos(angle/2), 0, 0, sin(angle/2)],
            interaction_types=["pick", "place"], asset="src/industrial_sim/parts.py",
        )
    return inventory


def registry(cfg):
    """Describe the initial layout. Dock and observation poses are world [x, y, yaw]."""
    records = {}
    for zone, row in cfg["stations"].items():
        kind, x, y, degrees, w, d, h = row
        angle = radians(degrees)
        height = {"charger": 0.91, "inspection": 1.87, "assembly": 2.061,
                  "reject": 1.0, "cabinet": 2.01 if zone == "G01" else 1.88}.get(kind, h)
        if kind == "line":
            title = "Input line" if zone == "B01" else "Output line"
            actions = ["feed", "convey", "stop", "detect", "pick"]
            center, size = (w/2 - 0.16, 0, h), (0.094, d - 0.042, 0.08)
            dock_local, facing = (w/2 + (0.35 if zone == "B01" else 0.45), 0, 0), angle + pi
            height += 0.576
        else:
            title, actions, center, size = _OPERATIONS[kind]
            if zone == "H01":
                title, center = "Maintenance", (0, -0.22, 1.015)
            if zone == "G01":
                title = "Electrical"
            if zone == "E01":
                title = "Finished goods"
            if kind == "cart":
                title = "Staging cart"
            offset = {"charger": 0.27, "cnc": 0.505, "mill": 0.505}.get(kind, 0.43)
            dock_local = (center[0], -d/2 - offset, 0)
            facing = angle + pi/2
        yaw = round(atan2(sin(facing), cos(facing)), 10)
        dock = _world(row, dock_local)[:2] + [yaw]
        approach = 0.08 if kind == "mill" else 0.40
        observation = [round(dock[0] - approach*cos(yaw), 8),
                       round(dock[1] - approach*sin(yaw), 8), yaw]
        region = {"cnc": "vise", "inspection": "nest", "reject": "ng"}.get(kind, actions[0])
        regions = [(region, center, size)]
        if kind == "inspection":
            regions += [("ok", (-0.571, -0.165, 0.792), (0.346, 0.267, 0.088)),
                        ("ng", (0.571, -0.165, 0.792), (0.346, 0.267, 0.088))]
        elif kind == "reject":
            regions += [("tray", (-0.35, 0, 0.718), (0.58, 0.49, 0.10))]
        elif kind == "line":
            regions = [("pick", center, size),
                       ("feed", (0.236 - w/2, 0, h), (0.34, 0.24, 0.15))]
        module = ("lines" if kind == "line" else
                  "hall" if kind in ("rack", "reject", "cart") else "stations")
        info = dict(
            id=zone, zone=zone, category=kind, title=title, parent="world",
            asset=f"src/industrial_sim/{module}.py", movable=False, navigation_target=True,
            world_position_m=[x, y, 0], yaw_rad=angle,
            world_quaternion_wxyz=[cos(angle/2), 0, 0, sin(angle/2)],
            size_m=[w, d, height], aabb_m=_envelope(row, height),
            dock=dock, observation=observation, interaction_types=actions,
            operation_local_m=list(center), operation_world_m=_world(row, center),
            approach_direction_world=[cos(yaw), sin(yaw), 0],
            interaction_regions=[dict(name=name, local_m=list(p), world_m=_world(row, p),
                                      size_m=list(dims)) for name, p, dims in regions],
        )
        if kind == "line":
            info.update(parts=_line_parts(zone, row, cfg.get("lateral_m")), speed_range_m_s=[0, 0.30],
                        actuator=zone + "_gate_drive", control_range_m=[0, 0.062],
                        sensor=zone + "_photoeye")
        elif kind == "cnc":
            info.update(actuator=zone + "_door_drive", control_range_m=[0, 0.96],
                        moving_body=zone + "_door")
        records[zone] = info
    return records


def _obstacles(cfg):
    for station, row in cfg["stations"].items():
        for box in _footprints(row):
            yield station, box
    w, d, _ = cfg["size"]
    for side in (-1, 1):
        yield "wall", (side*w/2, 0, 0, 0.12, d)
        yield "wall", (0, side*d/2, 0, w, 0.14)
        for y in (-6, -2, 2, 6):
            yield "pillar", (side*(w/2 - 0.17), y, 0, 0.32, 0.32)
        for x in (-1.81, 1.81):
            yield "bollard", (x, side*(d/2 - 0.54), 0, 0.234, 0.234)


def _overlap(a, b):
    """Separating-axis test on two rotated rectangles."""
    p, q = np.array(_corners(a)), np.array(_corners(b))
    for angle in (a[2], b[2]):
        axis = np.array([cos(angle), sin(angle)])
        for v in (axis, (-axis[1], axis[0])):
            u, t = p @ v, q @ v
            if u.max() <= t.min() or t.max() <= u.min():
                return False
    return True


def _grid(cfg, obstacles):
    w, d, _ = cfg["size"]
    columns, rows = round(w/PITCH), round(d/PITCH)
    x, y = np.meshgrid(np.arange(columns + 1)*PITCH - w/2, np.arange(rows + 1)*PITCH - d/2)
    clearance = np.full_like(x, np.inf)
    for _, (cx, cy, angle, width, depth) in obstacles:
        dx, dy = x - cx, y - cy
        u = np.abs(dx*cos(angle) + dy*sin(angle)) - width/2
        v = np.abs(dy*cos(angle) - dx*sin(angle)) - depth/2
        np.minimum(clearance, np.hypot(np.maximum(u, 0), np.maximum(v, 0)), out=clearance)
    free = clearance >= TRANSIT_RADIUS + PITCH/2
    distance = np.full_like(x, -1, dtype=int)
    origin = (rows//2, columns//2)
    queue = deque()
    if free[origin]:
        queue.append(origin)
        distance[origin] = 0
    while queue:
        i, j = queue.popleft()
        for k, col in ((i-1, j), (i+1, j), (i, j-1), (i, j+1)):
            if 0 <= k <= rows and 0 <= col <= columns and free[k, col] and distance[k, col] < 0:
                distance[k, col] = distance[i, j] + 1
                queue.append((k, col))
    return distance, clearance


def check(cfg):
    """Check an empty-base route to staging and a fixed-heading approach to each dock."""
    w, d, _ = cfg["size"]
    obstacles = list(_obstacles(cfg))
    failures, docks = [], {}
    distance, clearance = _grid(cfg, obstacles)
    for i, (zone, shape) in enumerate(obstacles):
        if zone not in cfg["stations"]:
            continue
        if any(abs(x) > w/2 or abs(y) > d/2 for x, y in _corners(shape)):
            failures.append(f"{zone} outside hall")
        for other, box in obstacles[i+1:]:
            if zone != other and _overlap(shape, box):
                failures.append(f"{zone} overlaps {other}")
    for zone, item in registry(cfg).items():
        x, y, yaw = item["dock"]
        ox, oy, _ = item["observation"]
        i, j = round((oy + d/2)/PITCH), round((ox + w/2)/PITCH)
        sweep = ((x+ox)/2, (y+oy)/2, yaw, 2*BASE_HALF + hypot(x-ox, y-oy), 2*BASE_HALF)
        blocked = sorted({oid for oid, box in obstacles if _overlap(sweep, box)})
        inside = 0 <= i < distance.shape[0] and 0 <= j < distance.shape[1]
        connected = bool(inside and distance[i, j] >= 0)
        if not connected:
            failures.append(f"{zone} staging point disconnected from R01")
        if blocked:
            failures.append(f"{zone} approach blocked by {', '.join(blocked)}")
        docks[zone] = dict(
            dock=item["dock"], connected=connected, blocked_by=blocked,
            route_m=round(int(distance[i, j])*PITCH, 3) if connected else None,
            staging_clearance_m=round(float(clearance[i, j]) - TRANSIT_RADIUS, 4) if inside else None,
        )
    # The end walls terminate the lane. Only lateral encroachments limit its width.
    aisle_width = w
    for name, box in obstacles:
        if name == "wall" and box[3] == w:
            continue
        projected = [p[0] for p in _corners(box)]
        aisle_width = min(aisle_width, 2*max(min(projected), -max(projected), 0))
    if aisle_width < cfg["aisle"] - 1e-6:
        failures.append("Central aisle narrower than specified")
    return dict(ok=not failures, failures=failures, grid_m=PITCH, transit_radius_m=TRANSIT_RADIUS,
                dock_half_width_m=BASE_HALF, reachable_cells=int((distance >= 0).sum()),
                aisle_required_m=cfg["aisle"], aisle_clear_m=round(aisle_width, 3), docks=docks,
                scope="Planar base access only. Arm, carried parts and autonomous navigation excluded.")


def draw(cfg, path):
    """Render the plan from the same station records used for geometry and access checks."""
    from PIL import Image, ImageDraw, ImageFont

    width, depth, _ = cfg["size"]
    records = registry(cfg)
    scale = min(1620/width, 1260/depth)
    image = Image.new("RGB", (2310, 1640), "#f2f5f5")
    pen = ImageDraw.Draw(image)
    ink, muted, grid = "#172e43", "#41617b", "#d8e3e8"
    orange, blue, green = "#e77827", "#005db1", "#087e76"

    def font(size, bold=False):
        weight = " Bold" if bold else ""
        candidates = (f"/System/Library/Fonts/Supplemental/Arial{weight}.ttf",
                      "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf")
        for name in candidates:
            try:
                return ImageFont.truetype(name, size)
            except OSError:
                continue
        return ImageFont.load_default(size=size)

    heading, subhead, label = font(58, True), font(27, True), font(24, True)
    regular, tiny = font(24), font(19)

    def text(point, value, face=regular, color=ink, anchor="mm"):
        pen.text(point, value, color, font=face, anchor=anchor)

    def px(x, y):
        return round(924 + x*scale), round(842 - y*scale)

    def polygon(box, color, outline=None, line=2):
        pen.polygon([px(*p) for p in _corners(box)], fill=color, outline=outline, width=line)

    def arrow(x, y, yaw, radius, color):
        tip = (x + radius*cos(yaw), y + radius*sin(yaw))
        p = [px(*tip)]
        for f in (-1, 1):
            p.append(px(x - radius*(0.52*cos(yaw) + f*0.72*sin(yaw)),
                        y - radius*(0.52*sin(yaw) - f*0.72*cos(yaw))))
        pen.polygon(p, fill=color)

    text((94, 73), "Precision parts factory", heading, anchor="lm")
    text((97, 137), f"Equipment plan    /    {width:g} × {depth:g} m    /    "
         "1 m grid    /    Origin at floor centre", subhead, muted, "lm")
    text((1708, 66), "N", subhead)
    pen.line([(1708, 86), (1708, 140)], ink, 5)
    pen.polygon([(1708, 79), (1694, 110), (1708, 102), (1722, 110)], ink)
    polygon((0, 0, 0, width, depth), "#ffffff")
    lane = cfg["aisle"]
    polygon((0, 0, 0, lane, depth), "#fff5d6")
    for x in range(-int(width/2), int(width/2)+1):
        pen.line([px(x, -depth/2), px(x, depth/2)], grid, 2)
        text((px(x, 0)[0], 1504), str(x), tiny, muted)
    for y in range(-int(depth/2), int(depth/2)+1):
        pen.line([px(-width/2, y), px(width/2, y)], grid, 2)
        text((80, px(0, y)[1]), str(y), tiny, muted)
    for side in (-1, 1):
        pen.line([px(side*lane/2, -depth/2), px(side*lane/2, depth/2)], "#ecaf23", 6)
    for y in (-5.2, 0.64, 5.2):
        arrow(0, y, pi/2, 0.19, "#cd921d")
    text(px(0, 3.48), "R01", subhead)
    text(px(0, 3.03), f"{lane:g} m clear", regular)
    for tag, box in _obstacles(cfg):
        if tag in ("wall", "pillar", "bollard"):
            polygon(box, ink)
    for zone, row in cfg["stations"].items():
        kind, x, y, degrees, w, d, _ = row
        color = green if kind in ("rack", "cart", "reject") else ink
        if kind == "line":
            color = blue
        for box in _footprints(row):
            polygon(box, color)
        if kind == "line":
            for q in (-0.66, 0.66):
                a, b, _ = _world(row, (q, 0, 0))
                arrow(a, b, radians(degrees), 0.125, "white")
        elif kind in ("cnc", "mill", "rack"):
            for sign in (-1, 1):
                polygon(_box(row, (sign*w*0.348, 0), (w*0.282, d*0.86)), None, "#99b9c5")
        if kind == "charger":
            x, y, _ = _world(row, (0, 0.063, 0))
        text(px(x, y), zone, label if kind != "charger" else tiny, "white")
        dx, dy, yaw = records[zone]["dock"]
        pen.line([px(dx, dy), px(dx + 0.427*cos(yaw), dy + 0.427*sin(yaw))], orange, 3)
        polygon((dx, dy, yaw, BASE_HALF*2, BASE_HALF*2), "#fff1e5", orange, 3)
        arrow(dx, dy, yaw, 0.161, orange)
    text((1790, 1504), "X (m)", tiny, muted)
    text((65, 174), "Y (m)", tiny, muted)
    text((1824, 80), "Station index", subhead, anchor="lm")
    text((1824, 135), "ID       Operation", tiny, muted, "lm")
    text((2242, 135), "X, Y (m)", tiny, muted, "rm")
    for index, (zone, info) in enumerate(sorted(records.items())):
        offset = 206 + index*68
        pen.line([(1824, offset-35), (2242, offset-35)], grid, 2)
        text((1824, offset), zone, label, anchor="lm")
        text((1890, offset), info["title"], tiny, anchor="lm")
        x, y, _ = info["world_position_m"]
        text((2242, offset), f"{x:.2f}, {y:.2f}", tiny, muted, "rm")
    pen.line([(1824, 1374), (2242, 1374)], grid, 2)
    text((1824, 1415), "Material flow", label, anchor="lm")
    sequence = ("A01", "B01", "C01", "C02", "B02", "D01", "E01")
    flow = " > ".join(key for key in sequence if key in records)
    text((1824, 1466), flow, tiny, muted, "lm")
    if all(key in records for key in ("D01", "E02")):
        text((1824, 1504), "D01 rejects go to E02", tiny, muted, "lm")
    for i, (name, color) in enumerate((("Machines & service", ink), ("Transfer", blue),
                                       ("Stock & sorting", green), ("Dock & approach", orange))):
        left = 118 + i*410
        pen.rectangle((left, 1565, left+27, 1592), color)
        text((left+43, 1579), name, regular, anchor="lm")
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    image.save(path)
