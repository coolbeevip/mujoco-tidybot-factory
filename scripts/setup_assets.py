"""Check the bundled assets, manifests and original MJCFs entirely offline."""

import hashlib
import json
from pathlib import Path

import mujoco as mj
from PIL import Image


ASSETS = Path(__file__).resolve().parents[1] / "assets"


def verify(directory):
    manifest = json.loads((directory / "source.json").read_text())
    for name, digest in manifest["sha256"].items():
        path = directory / name
        content = path.read_bytes()
        if hashlib.sha256(content).hexdigest() != digest:
            raise ValueError(f"Checksum mismatch in {directory.name}/{name}")
        if name in manifest.get("git_blobs", {}):
            blob = b"blob %d\0" % len(content) + content
            if hashlib.sha1(blob).hexdigest() != manifest["git_blobs"][name]:
                raise ValueError(f"Menagerie blob mismatch in {name}")
        if path.suffix.lower() in {".jpg", ".png"}:
            with Image.open(path) as image:
                image.verify()
    return manifest


def main():
    robot = ASSETS / "stanford_tidybot"
    for folder in (robot, ASSETS / "materials/wood", ASSETS / "materials/concrete"):
        manifest = verify(folder)
        print(f"{manifest['name']} verified {len(manifest['sha256'])} files")
    for scene in ("scene.xml", "scene_base.xml"):
        model = mj.MjModel.from_xml_path(str(robot / scene))
        print(
            f"{scene} compiled with {model.nmesh} meshes, "
            f"{model.njnt} joints and {model.ncam} cameras"
        )


if __name__ == "__main__":
    main()
