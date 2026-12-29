"""Equipment built in station-local metres. Operators approach from negative Y."""

from math import cos, pi, sin
from xml.etree import ElementTree as ET


_FRONT = (pi / 2, 0, 0)
_SIDE = (0, pi / 2, 0)
_STROKE = 0.96


def _cable(s, points, radius=0.009, mat="rubber"):
    for p, q in zip(points, points[1:]):
        s.rod(p, q, radius, mat, detail=2)


def _plate(s, x, y, z, width=0.34, height=0.19):
    s.box((x, y, z), (width + 0.012, 0.006, height + 0.012), "steel")
    s.box((x, y - 0.004, z), (width, 0.004, height), "white")
    s.label(s.id, (x, y - 0.007, z), width * 0.70, height * 0.66)
    for dx in (-1, 1):
        for dz in (-1, 1):
            s.cyl((x + dx * (width / 2 - 0.014), y - 0.008, z + dz * (height / 2 - 0.014)),
                  0.005, 0.005, "dark", euler=_FRONT, detail=2)


def _tower(s, x, y, z):
    s.cyl((x, y, z + 0.02), 0.060, 0.04, "dark")
    s.cyl((x, y, z + 0.07), 0.018, 0.06, "steel")
    for index, color in enumerate(("green", "amber", "red")):
        base = z + 0.10 + index * 0.073
        s.cyl((x, y, base + 0.005), 0.048, 0.010, "black")
        material = "lit_green" if color == "green" else color
        s.cyl((x, y, base + 0.0415), 0.045, 0.063, material, f"lamp_{color}")
    s.cyl((x, y, z + 0.33), 0.048, 0.022, "black")


def _pushbutton(s, x, y, z, color, radius=0.015):
    s.cyl((x, y - 0.005, z), radius * 1.28, 0.010, "steel", euler=_FRONT, detail=2)
    s.cyl((x, y - 0.014, z), radius, 0.016, color, euler=_FRONT)


def _estop(s, x, y, z):
    s.cyl((x, y - 0.005, z), 0.047, 0.010, "yellow", euler=_FRONT)
    s.cyl((x, y - 0.015, z), 0.019, 0.014, "black", euler=_FRONT)
    s.cyl((x, y - 0.030, z), 0.031, 0.020, "red", euler=_FRONT)


def _cnc_hmi(s, simple):
    s.box((0.99, -0.9325, 1.67), (0.49, 0.085, 0.91), "dark", "hmi", collide=True)
    s.box((0.99, -0.979, 1.925), (0.43, 0.009, 0.306), "black")
    s.box((0.975, -0.985, 1.925), (0.378, 0.006, 0.244), "grey")
    s.box((0.975, -0.989, 2.023), (0.373, 0.004, 0.037), "blue")
    s.box((0.99, -0.979, 1.545), (0.44, 0.008, 0.24), "black")
    _estop(s, 0.825, -0.975, 1.315)
    for i, color in enumerate(("green", "lit_green", "amber", "red")):
        _pushbutton(s, 0.945 + 0.075 * i, -0.975, 1.315, color)
    if simple:
        return
    # DRO display, mode selectors, numeric keypad and feed override.
    for i, row in enumerate(("X   120.00", "Y   -64.80", "Z     3.25")):
        s.label(row, (0.933, -0.990, 1.975 - 0.063 * i), 0.225, 0.037, detail=2)
        s.box((1.111, -0.990, 1.975 - 0.063 * i), (0.063, 0.006, 0.036),
              ("green", "green", "blue")[i], detail=2)
    for i in range(6):
        s.box((1.185, -0.99, 2.02 - i * 0.04), (0.021, 0.013, 0.023), "grey", detail=2)
    for row in range(6):
        for col in range(11):
            x = 0.796 + col * 0.036 + (0.025 if col > 6 else 0)
            color = "amber" if col == 10 and row in (0, 5) else "silver"
            s.box((x, -0.99, 1.635 - row * 0.036), (0.024, 0.017, 0.022), color, detail=2)
    for x in (0.945, 1.020, 1.095, 1.17):
        s.cyl((x, -0.99, 1.38), 0.019, 0.024, "black", euler=_FRONT, detail=2)
        s.box((x, -1.003, 1.389), (0.004, 0.004, 0.016), "white", detail=2)


def _cnc_door(s, simple):
    """One carriage with two glazed panels and a full-width physical opening."""
    door = s.body("door", (0.12, -0.94, 1.457))
    if not simple:
        # Equivalent rectangular inertia of the 28 kg steel and glass carriage.
        ET.SubElement(door.node, "inertial", pos="0 0 0", mass="28",
                      diaginertia="4.98 7.40 2.44")
        travel = f"0 {_STROKE}"
        ET.SubElement(door.node, "joint", name=s.name("door_slide"), type="slide",
                      axis="-1 0 0", limited="true", range=travel, damping="970")
        actuators = s.root.find("actuator")
        if actuators is None:
            actuators = ET.SubElement(s.root, "actuator")
        ET.SubElement(actuators, "position", name=s.name("door_drive"),
                      joint=s.name("door_slide"), kp="8400", ctrllimited="true",
                      ctrlrange=travel, forcelimited="true", forcerange="-900 900")
    door.box((0, 0, 0), (1.02, 0.05, 1.46), "dark", "door_panel", collide=True,
             rgba="0 0 0 0")
    for side in (-1, 1):
        x = side * 0.255
        door.box((x, 0, 0.585), (0.505, 0.05, 0.29), "dark")
        door.box((x, 0, -0.6175), (0.505, 0.05, 0.225), "dark")
        door.box((x, 0, -0.0325), (0.346, 0.017, 0.945), "glass")
        for edge in (-1, 1):
            door.box((x + edge * 0.213, 0, -0.0325), (0.080, 0.05, 0.945), "dark")
            if not simple:
                door.box((x + edge * 0.173, -0.012, -0.0325),
                         (0.012, 0.031, 0.945), "rubber", detail=2)
                door.box((x, -0.012, -0.0325 + edge * 0.473),
                         (0.35, 0.031, 0.012), "rubber", detail=2)
            door.box((side * 0.04, -0.047, edge * 0.425), (0.036, 0.046, 0.053), "black")
        door.cyl((side * 0.04, -0.067, 0), 0.016, 0.9, "steel", collide=True)


def _cnc_inside(s, simple):
    # Open front from x=-0.33 to +0.57. The tool sits above the removable vise.
    s.box((0.12, 0.31, 1.435), (0.9, 1.43, 1.51), "grey", "chamber_back", collide=True)
    s.box((0.12, -0.64, 0.7225), (0.84, 0.47, 0.085), "steel", "bed", collide=True)
    s.box((0.12, -0.695, 0.8025), (0.32, 0.205, 0.075), "silver", "fixture", collide=True)
    for i in (-1, 1):
        s.box((0.12 + i * 0.077, -0.695, 0.865), (0.07, 0.18, 0.05), "steel",
              collide=True)
    s.box((0.12, -0.575, 1.94), (0.36, 0.36, 0.50), "dark", "head", collide=True)
    s.cyl((0.12, -0.695, 1.595), 0.103, 0.19, "steel", "spindle", collide=True)
    s.cyl((0.12, -0.695, 1.46), 0.053, 0.08, "dark", collide=True)
    s.cyl((0.12, -0.695, 1.37), 0.015, 0.10, "silver", "tool", collide=True)
    if simple:
        return
    for sign in (-1, 1):
        x = 0.12 + sign * 0.32
        s.cyl((x, -0.431, 1.45), 0.026, 1.36, "steel", detail=2)
        s.box((x, -0.65, 2.154), (0.065, 0.39, 0.027), "led", detail=2)
        s.box((0.12 + sign * 0.077, -0.695, 0.893),
              (0.069, 0.178, 0.006), "dark", detail=2)
        s.cyl((0.12 + sign * 0.202, -0.695, 0.81), 0.026, 0.084, "dark",
              euler=_SIDE, detail=2)
        _cable(s, [(0.12 + sign * 0.146, -0.715, 1.78),
                   (0.12 + sign * 0.137, -0.787, 1.59),
                   (0.12 + sign * 0.074, -0.756, 1.448)], 0.014, "blue")
        s.cyl((0.12 + sign * 0.074, -0.756, 1.441), 0.017, 0.046, "orange", detail=2)
    for i in range(7):
        s.box((0.12, -0.837 + i * 0.069, 0.7655), (0.824, 0.013, 0.001), "dark", detail=2)
    for z in (1.53, 1.654):
        s.cyl((0.12, -0.695, z), 0.108, 0.014, "silver", detail=2)


def _guard(s):
    """A single collision sheet spans the welded mesh between the anchored posts."""
    y = -0.56
    for x in (-2.416, -1.91, -1.404):
        s.box((x, y, 0.013), (0.128, 0.165, 0.026), "yellow")
        s.box((x, y, 1.047), (0.046, 0.056, 2.042), "yellow")
        for dx in (-0.044, 0.044):
            s.cyl((x + dx, y - 0.054, 0.032), 0.009, 0.012, "steel", detail=2)
    for z in (0.12, 1.03, 2.042):
        s.box((-1.91, y, z), (1.015, 0.038, 0.042), "yellow")
    s.box((-1.91, y, 1.035), (1.06, 0.056, 2.07), "dark", "guard", collide=True,
          rgba="0 0 0 0")
    for i in range(1, 20):
        s.box((-2.416 + i * 0.0506, y, 1.08), (0.005, 0.005, 1.9), "amber")
    for i in range(1, 38):
        s.box((-1.91, y, 0.12 + i * 0.05), (1.01, 0.005, 0.005), "amber")


def cnc(s, simple=False):
    """Vertical machining centre. Background machines have fixed closed doors."""
    for x in (-1.179, 1.179):
        for y in (-0.798, 0.875):
            s.cyl((x, y, 0.027), 0.084, 0.054, "rubber")
            s.box((x, y, 0.067), (0.144, 0.144, 0.056), "steel")
    s.box((0, 0.035, 0.385), (2.69, 1.98, 0.59), "dark", "plinth", collide=True)
    for x, w in ((-0.84, 1.02), (0.96, 0.78)):
        s.box((x, 0.0675, 1.44), (w, 1.915, 1.52), "ivory", collide=True)
    s.box((0, 0.0675, 2.226), (2.7, 1.915, 0.056), "ivory", "roof", collide=True)
    s.box((0.12, -0.842, 2.205), (1.1, 0.306, 0.034), "dark", collide=True)
    s.box((0.12, -0.853, 0.70), (1.104, 0.272, 0.04), "silver", "sill", collide=True)
    s.box((0.105, 0.1, 2.43), (0.88, 1.37, 0.352), "ivory", collide=True)
    s.box((0.07, -0.681, 2.355), (0.747, 0.211, 0.22), "dark", collide=True)
    _plate(s, -0.851, -0.893, 2.018, 0.35, 0.207)
    _cnc_inside(s, simple)
    _cnc_door(s, simple)
    _cnc_hmi(s, simple)
    _tower(s, 0.814, -0.76, 2.254)
    if simple:
        return
    for x in (-1.309, -1.052, 0.689, 1.287):
        s.box((x, -0.891, 1.44), (0.005, 0.003, 1.51), "steel", detail=2)
    for x in (-1.316, -0.42, 0.691, 1.308):
        s.box((x, -0.957, 0.385), (0.005, 0.004, 0.57), "black", detail=2)
        for z in (0.144, 0.62):
            s.cyl((x + 0.017, -0.958, z), 0.006, 0.007, "steel", euler=_FRONT, detail=2)
    for i in range(7):
        s.box((-0.883, -0.959, 0.237 + 0.023 * i), (0.168, 0.009, 0.015), "black", detail=2)
    for side in (-1, 1):
        for y in (-0.441, 0.485):
            s.box((side * 1.351, y, 1.44), (0.004, 0.005, 1.5), "steel", detail=2)
            for i in range(8):
                s.box((side * 1.346, y, 0.223 + i * 0.041),
                      (0.009, 0.485, 0.025), "black", detail=2)
        s.box((side * 1.354, -0.66, 1.63), (0.008, 0.24, 0.34), "steel", detail=2)
        s.box((side * 1.359, -0.66, 1.741), (0.004, 0.217, 0.076), "yellow", detail=2)
        for i in range(5):
            s.box((side * 1.359, -0.66, 1.653 - 0.031 * i),
                  (0.004, 0.19, 0.012), "dark", detail=2)
    _guard(s)


def _bench(s):
    """T-slot frame, adjustable feet, rear service rail and 780 mm work surface."""
    s.box((0, 0, 0.756), (1.8, 0.90, 0.048), "silver", "worktop", collide=True)
    for side in (-1, 1):
        x = side * 0.821
        for y in (-0.377, 0.377):
            s.cyl((x, y, 0.015), 0.057, 0.03, "rubber")
            s.cyl((x, y, 0.048), 0.023, 0.036, "steel")
            s.box((x, y, 0.399), (0.064, 0.064, 0.666), "silver", collide=True)
            for offset in (-0.015, 0.015):
                s.box((x + offset, y - 0.032, 0.399), (0.006, 0.002, 0.665), "steel", detail=2)
                s.box((x + side * 0.032, y + offset, 0.399),
                      (0.002, 0.006, 0.665), "steel", detail=2)
            s.box((x, y, 0.086), (0.068, 0.068, 0.039), "dark", detail=2)
        for z in (0.235, 0.692):
            s.box((x, 0, z), (0.055, 0.69, 0.079), "silver", collide=True)
            s.box((x + side * 0.028, 0, z), (0.002, 0.69, 0.009), "steel", detail=2)
        y = side * 0.377
        s.box((0, y, 0.692), (1.578, 0.061, 0.08), "silver", collide=True)
        for z in (0.674, 0.710):
            s.box((0, y - 0.031, z), (1.57, 0.002, 0.007), "steel", detail=2)
    s.box((0, 0.377, 0.235), (1.578, 0.055, 0.075), "silver", collide=True)
    s.box((0, 0.335, 0.55), (1.58, 0.08, 0.16), "grey", collide=True)
    _plate(s, -0.592, -0.411, 0.647, 0.281, 0.143)


def assembly(s):
    """Guarded pneumatic press with an open front and a locating nest."""
    _bench(s)
    for x in (-0.535, 0.535):
        for y in (-0.331, 0.329):
            s.box((x, y, 1.25), (0.047, 0.047, 0.94), "silver", collide=True)
            s.box((x, y - 0.024, 1.25), (0.008, 0.002, 0.934), "steel", detail=2)
        s.box((x, 0, 1.69), (0.046, 0.617, 0.06), "silver", collide=True)
        s.box((x, 0, 1.22), (0.009, 0.618, 0.88), "glass", collide=True)
        for z in (0.82, 1.594):
            s.box((x, -0.28, z), (0.049, 0.056, 0.06), "dark", detail=2)
        # Opposed photoeyes on the loading face.
        s.box((x, -0.36, 1.085), (0.054, 0.034, 0.094), "dark")
        s.cyl((x, -0.381, 1.104), 0.009, 0.008, "lit_green", euler=_FRONT)
    for y in (-0.331, 0.329):
        s.box((0, y, 1.69), (1.023, 0.046, 0.06), "silver", collide=True)
    s.box((0, 0.329, 1.22), (1.023, 0.01, 0.88), "glass", collide=True)
    s.box((0, -0.331, 1.55), (1.023, 0.01, 0.22), "glass", collide=True)
    s.box((0, -0.331, 1.436), (1.023, 0.016, 0.014), "yellow")
    s.box((0, 0.027, 0.792), (0.69, 0.678, 0.024), "steel", collide=True)
    for x in (-0.132, 0.132):
        s.box((x, -0.012, 0.814), (0.046, 0.562, 0.02), "silver", collide=True)
        s.box((x, -0.174, 0.829), (0.072, 0.174, 0.010), "blue", collide=True)
        for y in (-0.28, 0.013, 0.119, 0.231):
            s.cyl((x, y, 0.8245), 0.006, 0.001, "dark", detail=2)
    s.box((0, -0.18, 0.837), (0.345, 0.19, 0.006), "silver", "fixture", collide=True)
    for x in (-0.074, 0.074):
        for y in (-0.117, -0.243):
            s.cyl((x, y, 0.855), 0.011, 0.03, "steel", collide=True)
    for x in (-0.27, 0.27):
        s.cyl((x, 0.144, 1.117), 0.039, 0.626, "silver", collide=True)
        for z in (0.845, 1.387):
            s.cyl((x, 0.144, z), 0.056, 0.08, "dark")
    s.box((0, 0.01, 1.461), (0.65, 0.49, 0.062), "steel", collide=True)
    s.cyl((0, -0.18, 1.602), 0.066, 0.22, "silver", "cylinder", collide=True)
    for z in (1.522, 1.706):
        s.box((0, -0.18, z), (0.146, 0.146, 0.047), "dark")
    s.cyl((0, -0.18, 1.328), 0.024, 0.204, "silver", "ram", collide=True)
    s.box((0, -0.18, 1.196), (0.17, 0.117, 0.06), "steel", collide=True)
    for i, z in enumerate((1.522, 1.706)):
        _cable(s, [(0.068, -0.18, z), (0.145, -0.18, z), (0.23, -0.055, 1.765 + i * 0.04),
                   (0.41, 0.14, 1.78 + i * 0.04), (0.51, 0.24 + i * 0.04, 1.62),
                   (0.51, 0.24 + i * 0.04, 0.784)], 0.009, "blue")
    s.box((0.72, -0.238, 0.872), (0.245, 0.207, 0.184), "ivory", "control", collide=True)
    _estop(s, 0.669, -0.342, 0.88)
    _pushbutton(s, 0.774, -0.342, 0.907, "lit_green", 0.018)
    _pushbutton(s, 0.774, -0.342, 0.843, "black", 0.018)
    _tower(s, 0.535, 0.329, 1.72)


def _inspection_camera(s):
    # The configured optical centre lies 2 mm below the lens, clear of the annulus.
    s.cyl((0, 0.318, 0.802), 0.078, 0.044, "dark", collide=True)
    s.cyl((0, 0.318, 1.323), 0.036, 0.998, "steel", collide=True)
    s.box((0, 0.09, 1.796), (0.059, 0.551, 0.052), "silver", collide=True)
    s.box((0, 0.076, 1.769), (0.018, 0.41, 0.005), "dark", detail=2)
    s.cyl((0, -0.145, 1.719), 0.022, 0.102, "steel", collide=True)
    s.box((0, -0.145, 1.611), (0.107, 0.096, 0.114), "dark", "camera_head", collide=True)
    s.cyl((0, -0.145, 1.49), 0.053, 0.128, "black", "lens_barrel", collide=True)
    s.cyl((0, -0.145, 1.424), 0.040, 0.004, "glass", "lens")
    for z in (1.448, 1.463, 1.523):
        s.cyl((0, -0.145, z), 0.056, 0.007, "steel", detail=2)
    _cable(s, [(0.04, -0.105, 1.637), (0.081, -0.078, 1.679), (0.079, 0.024, 1.779),
               (0.054, 0.21, 1.853), (0.037, 0.318, 1.825), (0.037, 0.318, 0.801)])
    # Fixed ring and clear central bore. Four bars provide an open collision proxy.
    s.box((0, 0.178, 1.398), (0.046, 0.297, 0.025), "steel", collide=True)
    for i in range(4):
        a = i * pi / 2
        s.box((0.143 * cos(a), -0.145 + 0.143 * sin(a), 1.395), (0.066, 0.23, 0.047),
              "dark", collide=True, euler=(0, 0, a), rgba="0 0 0 0")
    for i in range(32):
        a = i * pi / 16
        center = (0.143 * cos(a), -0.145 + 0.143 * sin(a))
        s.box((*center, 1.400), (0.066, 0.035, 0.040), "dark", euler=(0, 0, a))
        s.box((*center, 1.375), (0.055, 0.034, 0.010), "led", euler=(0, 0, a))


def _sort_tray(s, x, mat, name):
    s.box((x, -0.165, 0.786), (0.37, 0.293, 0.012), mat, name, collide=True)
    for side in (-1, 1):
        s.box((x + side * 0.179, -0.165, 0.836), (0.012, 0.293, 0.088), mat, collide=True)
        s.box((x, -0.165 + side * 0.14, 0.836), (0.346, 0.013, 0.088), mat, collide=True)
        s.box((x + side * 0.179, -0.165, 0.878), (0.022, 0.304, 0.011), mat, detail=2)
        s.box((x, -0.165 + side * 0.14, 0.878), (0.342, 0.023, 0.011), mat, detail=2)
    s.box((x, -0.313, 0.838), (0.114, 0.003, 0.05), "white")
    s.label(name.upper(), (x, -0.316, 0.838), 0.082, 0.03)


def inspection(s):
    """Optical gauge with a shallow nest and open, physically separate sort trays."""
    _bench(s)
    _inspection_camera(s)
    s.box((0, -0.145, 0.79), (0.45, 0.356, 0.02), "steel", "fixture", collide=True)
    for side in (-1, 1):
        s.box((0.074 * side, -0.145, 0.809), (0.029, 0.153, 0.018), "silver", collide=True)
        for y in (-0.271, -0.019):
            s.cyl((0.189 * side, y, 0.801), 0.007, 0.002, "black", detail=2)
    s.box((0, -0.056, 0.809), (0.176, 0.025, 0.018), "silver", collide=True)
    _sort_tray(s, -0.571, "blue", "ok")
    _sort_tray(s, 0.571, "red", "ng")
    # Inspection terminal, incident-light image and edge gauge.
    s.box((-0.549, 0.248, 0.793), (0.256, 0.172, 0.026), "dark", collide=True)
    s.cyl((-0.549, 0.248, 0.961), 0.028, 0.31, "steel", collide=True)
    s.box((-0.549, 0.204, 1.195), (0.505, 0.063, 0.308), "dark", "display", collide=True)
    s.box((-0.549, 0.169, 1.195), (0.464, 0.009, 0.267), "black")
    s.box((-0.549, 0.163, 1.305), (0.452, 0.005, 0.028), "blue", detail=2)
    s.box((-0.615, 0.161, 1.184), (0.196, 0.008, 0.159), "silver", detail=2)
    s.cyl((-0.615, 0.154, 1.184), 0.052, 0.008, "dark", euler=_FRONT, detail=2)
    for x in (-0.687, -0.543):
        for z in (1.127, 1.241):
            s.cyl((x, 0.154, z), 0.011, 0.008, "black", euler=_FRONT, detail=2)
    for i in range(3):
        s.box((-0.412, 0.158, 1.236 - 0.053 * i), (0.11 - 0.016 * i, 0.006, 0.019),
              "lit_green", detail=2)
    _cable(s, [(-0.486, 0.232, 1.119), (-0.473, 0.286, 1.027),
               (-0.52, 0.273, 0.879), (-0.52, 0.3, 0.78)])


def charger(s):
    """Low charging contacts, flared guides, bumpers and status beacon."""
    s.box((0, 0.081, 0.031), (1.13, 0.331, 0.062), "dark", "base", collide=True)
    s.box((0, 0.078, 0.477), (0.539, 0.282, 0.83), "ivory", "supply", collide=True)
    s.box((0, 0.078, 0.901), (0.547, 0.29, 0.018), "dark")
    s.box((0, -0.105, 0.156), (0.444, 0.084, 0.188), "steel", "dock", collide=True)
    s.box((0, -0.069, 0.518), (0.401, 0.012, 0.281), "dark")
    s.box((0, -0.08, 0.536), (0.271, 0.011, 0.094), "black")
    s.box((0, -0.089, 0.536), (0.222, 0.008, 0.042), "lit_green", "lamp_green")
    _plate(s, 0, -0.066, 0.775, 0.245, 0.122)
    for side in (-1, 1):
        x = side * 0.08
        s.box((x, -0.159, 0.145), (0.096, 0.024, 0.107), "rubber", collide=True)
        s.box((x, -0.1755, 0.145), (0.059, 0.009, 0.078), "amber",
              "positive" if side > 0 else "negative", collide=True)
        for z in (0.12, 0.17):
            s.cyl((x, -0.181, z), 0.005, 0.003, "steel", euler=_FRONT, detail=2)
        s.box((side * 0.426, -0.097, 0.052), (0.08, 0.286, 0.104), "yellow",
              collide=True, euler=(0, 0, side * 0.225))
        s.box((side * 0.426, -0.097, 0.112), (0.073, 0.281, 0.016), "rubber",
              euler=(0, 0, side * 0.225))
        s.cyl((side * 0.496, 0.083, 0.259), 0.055, 0.394, "yellow", collide=True)
        s.cyl((side * 0.496, 0.083, 0.455), 0.056, 0.025, "black")
        for z in (0.298, 0.382):
            s.cyl((side * 0.496, 0.083, z), 0.056, 0.05, "rubber")
        _cable(s, [(side * 0.25, 0, 0.571), (side * 0.319, 0, 0.571),
                   (side * 0.366, 0.039, 0.51), (side * 0.366, 0.039, 0.149),
                   (side * 0.326, -0.094, 0.107), (side * 0.22, -0.094, 0.107)], 0.021)
        for i in range(8):
            s.box((side * 0.27, 0.073, 0.629 + 0.023 * i),
                  (0.005, 0.176, 0.012), "steel", detail=2)


def _electrical(s):
    for x in (-0.394, 0.394):
        s.box((x, -0.268, 1.039), (0.779, 0.048, 1.906), "ivory", collide=True)
        side = 1 if x > 0 else -1
        s.box((side * 0.069, -0.298, 1.09), (0.064, 0.018, 0.224), "dark")
        s.cyl((side * 0.069, -0.312, 1.148), 0.018, 0.026, "steel", euler=_FRONT)
        s.box((side * 0.069, -0.326, 1.084), (0.021, 0.022, 0.144), "black")
        for z in (0.195, 1.05, 1.883):
            s.cyl((side * 0.763, -0.294, z), 0.016, 0.097, "steel", detail=2)
        s.box((x, -0.303, 0.418), (0.329, 0.023, 0.29), "grey")
        for i in range(10):
            s.box((x, -0.317, 0.301 + i * 0.026), (0.29, 0.009, 0.013), "steel", detail=2)
        _cable(s, [(x, 0.222, 0.075), (x, 0.222, 0.031),
                   (side * 0.712, 0.222, 0.031), (side * 0.712, 0.222, 0.078)], 0.024)
    s.box((0.398, -0.30, 1.435), (0.456, 0.022, 0.267), "dark")
    s.box((0.398, -0.316, 1.476), (0.421, 0.015, 0.124), "black")
    for i, color in enumerate(("lit_green", "amber", "red", "white", "blue")):
        _pushbutton(s, 0.234 + i * 0.082, -0.311, 1.362, color, 0.019)
    _estop(s, 0.398, -0.292, 1.151)
    _plate(s, -0.46, -0.295, 1.775)
    s.box((-0.391, -0.295, 1.28), (0.292, 0.006, 0.127), "yellow")
    s.label("400 V", (-0.391, -0.3, 1.28), 0.223, 0.071)


def _tool_chest(s):
    for x in (-0.394, 0.394):
        for i in range(5):
            z = 0.174 + 0.176 * i
            s.box((x, -0.266, z), (0.774, 0.044, 0.167), "blue", collide=True)
            s.box((x, -0.306, z + 0.045), (0.69, 0.038, 0.026), "silver")
            s.box((x, -0.297, z - 0.019), (0.153, 0.017, 0.049), "steel", detail=2)
            s.box((x, -0.308, z - 0.019), (0.139, 0.006, 0.036), "paper", detail=2)
    s.box((0, 0, 0.99), (1.6, 0.6, 0.05), "wood", "counter", collide=True)
    s.box((0, 0.243, 1.446), (1.563, 0.077, 0.862), "grey", "tool_board", collide=True)
    for x in (-0.762, 0.762):
        s.box((x, 0.189, 1.446), (0.045, 0.074, 0.862), "steel")
    _plate(s, -0.465, 0.201, 1.693)
    for z in (1.362, 1.709):
        s.box((0.292, 0.175, z), (0.778, 0.066, 0.04), "dark")
        for index in range(7):
            x = -0.045 + index * 0.109
            length = 0.106 + index * 0.015
            s.cyl((x, 0.13, z), 0.026, 0.013, "steel", euler=_FRONT, detail=2)
            s.cyl((x, 0.13, z - length / 2), 0.009, length, "silver", detail=2)
            s.cyl((x, 0.13, z - length), 0.015, 0.089,
                  "orange" if z > 1.4 else "blue", detail=2)
    s.box((-0.485, 0.135, 1.2), (0.359, 0.139, 0.291), "steel")
    for x in (-0.568, -0.402):
        for z in (1.139, 1.268):
            s.box((x, 0.056, z), (0.157, 0.118, 0.112), "orange")
            s.box((x, -0.005, z), (0.091, 0.009, 0.044), "paper", detail=2)


def cabinet(s):
    """G01 distributes power. H01 stores service tools at the maintenance bench."""
    electrical = s.id == "G01"
    top = 2.01 if electrical else 0.965
    s.box((0, 0.041, 0.041), (1.50, 0.506, 0.082), "black", "plinth", collide=True)
    s.box((0, 0.028, (top + 0.082) / 2), (1.6, 0.544, top - 0.082),
          "steel" if electrical else "dark", "shell", collide=True)
    if electrical:
        _electrical(s)
    else:
        _tool_chest(s)
