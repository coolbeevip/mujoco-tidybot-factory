"""Free workpieces for the two transfer lines. Dimensions are full extents in SI."""

from math import cos, pi, sin, tan
from xml.etree.ElementTree import SubElement


# Envelope (m), mass (kg), sliding coefficient, suggested grasp axis.
CATALOG = {
    "flange": ((.090, .080, .060), .285, .52, "y"),
    "carriage": ((.095, .060, .046), .220, .56, "y"),
    "sleeve": ((.058, .058, .062), .186, .43, "radial"),
    "carton": ((.090, .054, .053), .092, .72, "y"),
    "coupling": ((.054, .054, .063), .064, .59, "radial"),
    "gear": ((.076, .076, .032), .162, .48, "radial"),
    "module": ((.085, .056, .033), .079, .61, "y"),
    "housing": ((.094, .058, .041), .085, .61, "y"),
    "plug": ((.063, .046, .041), .057, .66, "y"),
    "billet": ((.056, .056, .074), .252, .46, "radial"),
}

LOADOUT = {
    "B01": ("flange", "carriage", "sleeve", "carton", "coupling"),
    "B02": ("gear", "module", "housing", "plug", "billet"),
}
BORE = {"flange": .020, "sleeve": .015, "coupling": .012, "gear": .011}


def describe(kind):
    """Expose the same approximate inertia and contact parameters used in MJCF."""
    (x, y, z), mass, mu, axis = CATALOG[kind]
    if axis == "radial":
        r2 = (x / 2) ** 2 + BORE.get(kind, 0) ** 2
        moment = mass * (3 * r2 + z * z) / 12
        inertia = (moment, moment, mass * r2 / 2)
    else:
        # Equivalent homogeneous box. The flange excludes the center bore.
        r = BORE.get(kind, 0)
        hole = mass * pi * r**2 / (x * y - pi * r**2)
        inertia = tuple(
            ((mass + hole) * a - hole * b) / 12
            for a, b in ((y*y + z*z, 3*r*r + z*z), (x*x + z*z, 3*r*r + z*z),
                         (x*x + y*y, 6*r*r))
        )
    return dict(kind=kind, size_m=[x, y, z], mass_kg=mass, inertia_kg_m2=list(inertia),
                friction=[mu, .002, .0001], grip_axis=axis, grip_center_m=[0, 0, 0],
                place_center_m=[0, 0, -z / 2], bore_radius_m=BORE.get(kind, 0))


def _fmt(row):
    return " ".join(f"{v:.10g}" for v in row)


def _annulus(s, kind, mat, x, y, z):
    """Turn a chamfered bore through round stock or a rectangular mounting flange."""
    radius = BORE[kind]
    vertices, faces = [], []
    half = z / 2
    bevel = .001
    # Walk around the cross section from lower bore to flange edge and back.
    profile = [(0, bevel, -half), (1, -bevel, -half), (1, 0, -half + bevel),
               (1, 0, half - bevel), (1, -bevel, half), (0, bevel, half),
               (0, 0, half - bevel), (0, 0, -half + bevel)]
    n = 64
    for i in range(n):
        angle = 2 * pi * i / n
        a, b = cos(angle), sin(angle)
        edge = x / 2
        if kind == "flange":
            edge = min(x / (2 * max(abs(a), 1e-9)), y / (2 * max(abs(b), 1e-9)))
        for j, (outer, delta, h) in enumerate(profile):
            r = (edge if outer else radius) + delta
            vertices.extend((a * r, b * r, h))
            k, next_ring = i * 8, ((i + 1) % n) * 8
            p = (j + 1) % 8
            faces.extend((k + j, next_ring + p, k + p, k + j, next_ring + j, next_ring + p))
    name = s.name(kind + "_turned")
    SubElement(s.root.find("asset"), "mesh", name=name, vertex=_fmt(vertices),
               face=" ".join(map(str, faces)))
    visual = s.box((0, 0, 0), (x, y, z), mat)
    del visual.attrib["size"]
    visual.attrib.update(type="mesh", mesh=name)
    # Compound collision proxies retain the full clearance of the center bore.
    if kind == "flange":
        for side in (-1, 1):
            s.box((side * (x/2 + radius)/2, 0, 0), (x/2 - radius, y, z), mat, collide=True)
            s.box((0, side * (y/2 + radius)/2, 0), (2*radius, y/2 - radius, z),
                  mat, collide=True)
    else:
        mid = (x / 2 + radius) / 2
        for i in range(10):
            angle = 2 * pi * i / 10
            s.box((mid * cos(angle), mid * sin(angle), 0),
                  (x/2 - radius, x * tan(pi/10), z), mat,
                  euler=(0, 0, angle), collide=True)
    for geom in s.node.findall("geom"):
        if geom is not visual:
            geom.attrib.pop("material", None)
            geom.attrib.update(group="3", rgba="0 0 0 0")


def _flange(s, x, y, z):
    _annulus(s, "flange", "silver", x, y, z)
    for side in (-1, 1):
        for sign in (-1, 1):
            mount = (sign * .033, side * .028)
            s.cyl((*mount, z/2 + .0001), .0052, .0003, "steel")
            s.cyl((*mount, z/2 + .0003), .0035, .0003, "black")
            for r, h, mat in ((.0059, .0001, "steel"), (.004, .0004, "dark")):
                s.cyl((sign * .029, side * (y/2 + h), 0), r, .00035, mat,
                      euler=(pi/2, 0, 0), detail=2)
        s.cyl((side * (x/2 + .0001), 0, 0), .006, .00035, "dark",
              euler=(0, pi/2, 0), detail=2)


def _shape(s, kind, x, y, z):
    h = z / 2
    if kind == "flange":
        _flange(s, x, y, z)
    elif kind in BORE:
        mat = {"gear": "steel", "sleeve": "silver", "coupling": "blue"}[kind]
        _annulus(s, kind, mat, .061 if kind == "gear" else x, y, z)
        if kind == "gear":
            for i in range(16):
                a = i * pi / 8
                s.box((.034 * cos(a), .034 * sin(a), 0), (.008, .0065, z - .002),
                      "silver", euler=(0, 0, a), collide=True)
        if kind == "coupling":
            for i in range(12):
                a = i * pi / 6
                s.box((.027 * cos(a), .027 * sin(a), 0), (.002, .004, .032),
                      "dark", euler=(0, 0, a), detail=2)
    elif kind == "billet":
        s.cyl((0, 0, -.004), x / 2, z - .008, "steel", collide=True)
        s.cyl((0, 0, h - .004), .021, .008, "silver", collide=True)
        s.cyl((0, 0, h + .0001), .004, .0003, "ink", detail=2)
    elif kind == "carriage":
        s.box((0, 0, -.007), (x, y, z - .014), "silver", collide=True)
        for side in (-1, 1):
            s.box((side * .036, 0, h - .007), (.023, y, .014), "silver", collide=True)
            for sign in (-1, 1):
                s.cyl((side * .036, sign * .017, h + .0001), .0041, .0003, "dark")
        s.cyl((0, 0, h - .0138), .017, .0005, "steel")
    elif kind == "housing":
        s.box((0, 0, -h + .002), (x, y, .004), "blue", collide=True)
        for side in (-1, 1):
            s.box((side * (x/2 - .002), 0, .002), (.004, y, z - .004), "blue", collide=True)
            s.box((0, side * (y/2 - .002), .002), (x - .008, .004, z - .004), "blue", collide=True)
    elif kind == "module":
        s.box((0, 0, -.005), (x, y, z - .010), "dark", collide=True)
        s.box((0, 0, h - .009), (x - .003, y - .003, .002), "pcb", collide=True)
        s.box((-.006, 0, h - .004), (.036, .029, .008), "black", collide=True)
        for i in range(6):
            s.box((.031, i * .007 - .0175, h - .005), (.012, .004, .006), "silver", detail=2)
    elif kind == "plug":
        s.box((-.007, 0, 0), (x - .014, y, z), "ivory", collide=True)
        for i in range(3):
            s.cyl((x/2 - .007, i * .012 - .012, 0), .004, .014, "steel",
                  euler=(0, pi/2, 0), collide=True)
        s.box((-.011, 0, h), (.014, .025, .002), "amber", detail=2)
    elif kind == "carton":
        s.box((0, 0, 0), (x, y, z), "paper", collide=True)
        s.box((0, 0, h), (.019, y, .0005), "wood")
        s.box((.023, 0, h), (.018, .034, .0006), "white")
        for i in range(5):
            s.box((.023, i * .004 - .008, h + .0004), (.013, .0018, .0003), "ink", detail=2)


def build_part(line, index, x, y, surface):
    kind = LOADOUT[line.id][index]
    specs = describe(kind)
    dims = specs["size_m"]
    part = line.free(f"part_{index:02}", (x, y, surface + dims[2] / 2 + .0002))
    SubElement(part.node, "inertial", pos="0 0 0", mass=str(specs["mass_kg"]),
               diaginertia=_fmt(specs["inertia_kg_m2"]))
    _shape(part, kind, *dims)
    for geom in part.node.findall("geom"):
        if geom.get("contype") != "0":
            geom.attrib.update(friction=_fmt(specs["friction"]), solref=".007 1",
                               solimp=".94 .99 .001")
