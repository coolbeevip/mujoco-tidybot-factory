"""Shared finish palette and generated MJCF texture assets."""

import hashlib
from pathlib import Path
import numpy as np
from PIL import Image, ImageFont, ImageDraw
from .builder import elem

ROOT = Path(__file__).resolve().parents[2]


def png(im, path):
    if not path.is_file():
        im.save(path)
    return "../../assets/native/" + path.name


def install(root, cfg):
    cache = ROOT / "assets/native"
    cache.mkdir(exist_ok=True)
    asset = root.find("asset")
    used = {e.get("name") for e in asset.findall("material")}
    y, x = np.indices((256, 256))
    weave = np.uint8(210 + 19 * np.cos(x * np.pi / 2) + 12 * np.sin(y * np.pi / 3 + x * np.pi / 6))
    for name, parameters in cfg["palette"].items():
        if name in used:
            continue
        color, metal, rough, *extra = parameters
        opacity, glow = (extra + [1, 0])[0], extra[1] if len(extra) > 1 else 0
        rgba = [v / 255 for v in bytes.fromhex(color)] + [opacity]
        args = {}
        if name in ("concrete", "wood", "belt"):
            if name == "belt":
                im = Image.fromarray(weave).convert("RGB")
            else:
                im = Image.open(ROOT / "assets/materials" / name / "color.jpg").convert("RGB")
                rgba = [0.74, 0.80, 0.86, 1] if name == "concrete" else [1, 1, 1, 1]
            path = png(im, cache / (name + ".png"))
            elem(asset, "texture", name=name + "_map", type="2d", file=path)
            args = dict(
                texture=name + "_map",
                texuniform=True,
                texrepeat={"concrete": [0.36, 0.36], "wood": [0.8, 0.8], "belt": [3, 3]}[name],
            )
        elem(
            asset,
            "material",
            name=name,
            rgba=rgba,
            metallic=metal,
            roughness=rough,
            shininess=1 - rough,
            specular=0.14 + 0.48 * metal,
            emission=min(1, glow),
            **args,
        )


def nameplates(root, labels):
    """Tightly cropped text on a thin box, native UV mesh shares the label transform."""
    asset = root.find("asset")
    cache = ROOT / "assets/native"
    font = ImageFont.load_default(size=78)
    geoms = {g.get("name"): g for g in root.find("worldbody").iter("geom")}
    for name, item in labels.items():
        g = geoms[name]
        txt = item["text"]
        w, h = item["width"] / 2, item["height"] / 2
        bright = item["mat"] == "white"
        key = "print_" + hashlib.sha1((txt + item["mat"]).encode()).hexdigest()[:12]
        if asset.find(f'material[@name="{key}"]') is None:
            x, y, a, b = font.getbbox(txt)
            im = Image.new("RGB", (a - x + 8, b - y + 8), "#245c4c" if bright else "#e0e4ea")
            ImageDraw.Draw(im).text(
                (4 - x, 4 - y), txt, font=font, fill="white" if bright else "#14181b"
            )
            elem(asset, "texture", name=key, file=png(im, cache / (key + ".png")), type="2d")
            elem(asset, "material", name=key, texture=key, specular=0.03)
        mesh = "badge_" + name
        elem(
            asset,
            "mesh",
            name=mesh,
            vertex=[-w, 0, -h, w, 0, -h, w, 0, h, -w, 0, h, 0, 0.0006, 0],
            face=[0, 1, 2, 0, 2, 3, 4, 1, 0, 4, 2, 1, 4, 3, 2, 4, 0, 3],
            texcoord=[0, 1, 1, 1, 1, 0, 0, 0, 0.5, 0.5],
        )
        g.attrib.pop("size")
        g.attrib.update(type="mesh", mesh=mesh, material=key)
