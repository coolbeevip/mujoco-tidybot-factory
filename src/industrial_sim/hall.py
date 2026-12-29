"""Architectural kit, safety markings, mobile carts and storage."""

from math import pi
from .builder import Builder


def hall(root, cfg, quality):
    w, d, h = cfg["size"]
    x, y = w / 2, d / 2
    s = Builder(root, "R01", quality=quality)
    s.box(
        (0, 0, -0.08), (w, d, 0.16), "concrete", "floor", collide=True, friction=[0.84, 0.004, 0.0001]
    )
    for i in range(-int(x) + 1, int(x), 3):
        s.box((i, 0, 0.00012), (0.004, d, 0.00022), "steel", detail=2)
    for j in range(-int(y) + 1, int(y), 3):
        s.box((0, j, 0.00012), (w, 0.004, 0.00022), "steel", detail=2)
    for side in (-1, 1):
        s.box((side * (cfg["aisle"] / 2 + 0.033), 0, 0.00044), (0.065, d, 0.0004), "yellow")
        for sign in (-1, 1):
            s.box((side * (x + 1.24) / 2, sign * 1.48, 0.00044), (x - 1.24, 0.047, 0.0004), "yellow")
    for j in [-5, 0, 4.9]:
        s.box((0, j, 0.00051), (0.085, 0.51, 0.0005), "white")
        for a in [-1, 1]:
            s.box(
                (a * 0.113, j + 0.185, 0.00051),
                (0.075, 0.335, 0.0005),
                "white",
                euler=(0, 0, a * 0.81),
            )
    for sign in [-1, 1]:
        a = sign * x
        for z, dz in [(0.48, 0.96), (1.69, 1.46), (h - 0.36, 0.72)]:
            s.box((a, 0, z), (0.12, d, dz), "grey" if z < 1 else "ivory", collide=True)
        s.box((a, 0, (h + 1.7) / 2), (0.035, d, h - 3.14), "pane", collide=True)
        for z in [2.43, 3.20, 4, h - 0.72]:
            s.box((a - sign * 0.06, 0, z), (0.11, d, 0.055), "steel")
        for j in range(-int(y), int(y) + 1):
            s.box((a - sign * 0.06, j, 3.56), (0.086, 0.052, 2.34), "steel")
            s.box((a - sign * 0.061, j, 1.63), (0.045, 0.012, 1.39), "silver", detail=2)
        for j in [-6, -2, 2, 6]:
            s.box((a - sign * 0.17, j, h / 2), (0.24, 0.22, h), "steel", collide=True)
            s.box((a - sign * 0.17, j, 0.13), (0.32, 0.32, 0.26), "dark", collide=True)
            for k in range(4):
                s.box((a - sign * 0.17, j, 0.36 + 0.19 * k), (0.26, 0.23, 0.093), "yellow", detail=2)
        b = sign * y
        s.box((0, b, h / 2), (w, 0.14, h), "ivory", collide=True)
        s.box((0, b - sign * 0.077, 0.43), (w, 0.03, 0.86), "grey")
        for i in range(-int(x), int(x)):
            s.box((i, b - sign * 0.08, h / 2), (0.019, 0.018, h), "silver", detail=2)
        s.box((0, b - sign * 0.11, 1.92), (3.4, 0.06, 3.84), "steel")
        for j in range(35):
            s.box((0, b - sign * 0.144, 0.12 + j * 0.107), (3.38, 0.02, 0.012), "grey", detail=2)
        for i in (-1.81, 1.81):
            s.box((i, b - sign * 0.12, 1.99), (0.17, 0.23, 3.98), "dark")
            s.cyl((i, b - sign * 0.54, 0.5), 0.067, 1, "yellow", collide=True)
            s.cyl((i, b - sign * 0.54, 0.78), 0.069, 0.13, "black")
            s.cyl((i, b - sign * 0.54, 0.025), 0.117, 0.05, "steel")
        s.box((0, b - sign * 0.13, 3.98), (3.86, 0.36, 0.29), "silver")
        s.box((4.7, b - sign * 0.13, 1.12), (1.1, 0.12, 2.24), "steel")
        s.box((4.7, b - sign * 0.201, 1.58), (0.68, 0.025, 0.6), "pane")
        s.box((4.7, b - sign * 0.19, 2.49), (0.6, 0.05, 0.22), "green")
        s.label("EXIT", (4.7, b - sign * 0.218, 2.49), 0.43, 0.14, "white", 0 if sign > 0 else pi)
        s.cyl((3.37, b - sign * 0.21, 0.56), 0.096, 0.7, "red")
        s.cyl((3.37, b - sign * 0.21, 0.945), 0.035, 0.09, "steel")
        s.box((3.37, b - sign * 0.21, 1.02), (0.18, 0.045, 0.045), "black")
        s.rod((3.36, b - sign * 0.21, 0.97), (3.2, b - sign * 0.29, 0.53), 0.013, "rubber")
    roof = Builder(root, "ROOF", quality=quality)
    roof.box((0, 0, h + 0.045), (w, d, 0.09), "grey")
    for j in range(-6, 7, 3):
        for dz in [0.15, 0.52]:
            roof.box((0, j, h - dz), (w, 0.16, 0.066), "steel")
        for i in range(-8, 9):
            roof.rod((i - 0.5, j, h - 0.15), (i, j, h - 0.52), 0.026, "silver", detail=2)
            roof.rod((i + 0.5, j, h - 0.15), (i, j, h - 0.52), 0.026, "silver", detail=2)
        roof.rod((-x, j + 0.28, h - 0.65), (x, j + 0.28, h - 0.65), 0.043, "red")
    for i in [-7.2, -3.65, 0, 3.65, 7.2]:
        roof.box((i, 0, h - 0.06), (0.09, d, 0.12), "silver")
        roof.rod((i + 0.59, -y, h - 0.72), (i + 0.59, y, h - 0.72), 0.028, "red")
        roof.box((i - 0.51, 0, h - 0.65), (0.24, d, 0.075), "steel")
        if abs(i) > 3:
            roof.rod((i - 0.91, -y, h - 0.86), (i - 0.91, y, h - 0.86), 0.165, "silver")
        for j in [-5, -2.5, 0, 2.5, 5]:
            for k in [-0.61, 0.61]:
                roof.rod((i, j + k, h - 0.11), (i, j + k, h - 1.06), 0.009, "steel")
            roof.box((i, j, h - 1.03), (0.36, 1.64, 0.085), "white")
            roof.box((i, j, h - 1.083), (0.295, 1.58, 0.026), "led")
            roof.rod((i - 0.51, j, h - 0.059), (i - 0.51, j, h - 0.61), 0.015, "steel")
            if abs(i) > 3:
                roof.rod((i - 0.91, j, h - 0.1), (i - 0.91, j, h - 0.7), 0.013, "dark")
                roof.cyl(
                    (i - 0.91, j, h - 0.86), 0.172, 0.03, "steel", euler=(pi / 2, 0, 0), detail=2
                )
    for g in roof.node.iter("geom"):
        g.set("group", "4")


def dock(s, xy, yaw):
    t = s.body("dock", [*xy, 0], yaw)
    for i in [-1, 1]:
        for j in [-1, 1]:
            t.box((0.398 * i, 0.315 * j, 0.001), (0.22, 0.026, 0.00045), "white")
            t.box((0.49 * i, 0.237 * j, 0.001), (0.035, 0.18, 0.00045), "white")


def tote(s, x, y, z, mat="blue", w=0.54, d=0.38, h=0.245, divided=False):
    """Five physical panels keep the internal volume usable."""
    s.box((x, y, z + 0.009), (w, d, 0.018), mat, collide=True)
    for a in (-1, 1):
        s.box((x + a * (w - 0.014) / 2, y, z + h / 2), (0.014, d, h), mat, collide=True)
        s.box((x, y + a * (d - 0.014) / 2, z + h / 2), (w - 0.028, 0.014, h), mat, collide=True)
        s.box((x + a * w / 2, y, z + h - 0.013), (0.034, d + 0.04, 0.028), mat)
        s.box((x, y + a * d / 2, z + h - 0.013), (w + 0.04, 0.032, 0.028), mat)
        s.box((x, y + a * (d / 2 + 0.007), z + h - 0.052), (0.123, 0.022, 0.035), "dark", detail=2)
        s.box((x, y + a * (d / 2 + 0.021), z + h - 0.031), (0.153, 0.013, 0.023), mat, detail=2)
        for u in (-0.435, -0.27, 0.27, 0.435):
            s.box((x + u * w, y + a * d / 2, z + h * 0.50), (0.011, 0.023, h * 0.91), mat, detail=2)
    if divided:
        for offset in [-w / 6, w / 6]:
            s.box((x + offset, y, z + h / 2), (0.009, d - 0.028, h * 0.87), mat, collide=True)
        s.box((x, y, z + h / 2), (w - 0.028, 0.01, h * 0.87), mat, collide=True)


def rack(s, seed):
    for i in (-1, 1):
        for j in (-1, 1):
            x, y = i * 1.305, j * 0.43
            s.box((x, y, 1.52), (0.08, 0.08, 3.04), "blue", collide=True)
            s.box((x, y, 0.026), (0.15, 0.14, 0.052), "steel")
            for k in range(19):
                s.box((x, y - 0.041, 0.16 + k * 0.15), (0.019, 0.004, 0.047), "dark", detail=2)
        for k in range(4):
            s.rod(
                (i * 1.31, -0.43 * (-1) ** k, 0.12 + k * 0.69),
                (i * 1.31, 0.43 * (-1) ** k, 0.81 + k * 0.69),
                0.025,
                "steel",
            )
    for n in range(4):
        h = 0.18 + 0.73 * n
        s.box((0, 0, h - 0.042), (2.55, 0.82, 0.084), "steel", collide=True)
        for j in [-1, 1]:
            s.box((0, j * 0.429, h - 0.05), (2.58, 0.07, 0.106), "orange", collide=True)
        s.box((0, -0.471, h - 0.05), (0.30, 0.012, 0.083), "white")
        s.label(f"{s.id}-{n + 1}", (0, -0.478, h - 0.05), 0.259, 0.058)
        for j in (-1, 1):
            x = j * 0.625
            kind = ["wood", "wood", "blue", "silver"][n]
            for k in [-0.48, 0, 0.48]:
                s.box((x + k, 0, h + 0.043), (0.115, 0.74, 0.086), kind, collide=True)
            s.box((x, 0, h + 0.101), (1.16, 0.758, 0.03), kind, collide=True)
            for k in [-1, 1]:
                u = x + k * 0.277
                if (n + seed + j) % 3 == 0:
                    s.box((u, 0, h + 0.293), (0.49, 0.56, 0.354), "paper", collide=True)
                    s.box((u, -0.282, h + 0.293), (0.049, 0.004, 0.354), "wood", detail=2)
                    s.box((u + 0.12, -0.285, h + 0.32), (0.139, 0.005, 0.085), "white", detail=2)
                else:
                    tote(
                        s,
                        u,
                        -0.07,
                        h + 0.116,
                        "blue" if j == 1 or n % 2 else "grey",
                        0.49,
                        0.46,
                        0.31,
                    )


def reject(s):
    s.box((0, 0, 0.663), (1.5, 0.8, 0.074), "silver", "platform", collide=True)
    for i in [-1, 1]:
        for j in [-1, 1]:
            s.box((0.69 * i, 0.345 * j, 0.314), (0.062, 0.062, 0.628), "steel", collide=True)
    tote(s, -0.35, 0, 0.70, "blue", 0.61, 0.52, 0.12, True)
    tote(s, 0.35, 0, 0.70, "red", 0.6, 0.52, 0.29)
    s.box((0, -0.411, 0.667), (0.29, 0.02, 0.10), "white")
    s.label("E02", (0, -0.423, 0.667), 0.19, 0.071)


def cart(s):
    for i in [-1, 1]:
        for j in [-1, 1]:
            s.cyl(
                (i * 0.51, j * 0.26, 0.069),
                0.069,
                0.041,
                "rubber",
                collide=True,
                euler=(pi / 2, 0, 0),
            )
            s.box((i * 0.51, j * 0.26, 0.508), (0.045, 0.042, 0.792), "silver", collide=True)
    for z in [0.18, 0.86]:
        s.box((0, 0, z), (1.14, 0.67, 0.052), "steel", collide=True)
    s.rod((-0.51, -0.26, 0.88), (-0.51, -0.26, 1.089), 0.019, "silver")
    s.rod((-0.51, 0.26, 0.88), (-0.51, 0.26, 1.089), 0.019, "silver")
    s.rod((-0.51, -0.26, 1.089), (-0.51, 0.26, 1.089), 0.019, "rubber")
    tote(s, 0, 0, 0.886, "blue", 0.83, 0.48, 0.19, True)
    tote(s, 0, 0, 0.206, "grey", 0.83, 0.48, 0.26)
