"""Build, reopen and evaluate the digital twin from MuJoCo world transforms."""

import hashlib
import json
import sys
from pathlib import Path
from time import perf_counter

import bpy
import numpy as np
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
from geometry import assemble


def apply(frame):
    for name, pose in zip(payload["names"], frame["bodies"], strict=True):
        obj = objects["body/" + name]
        obj.location = pose[:3]
        obj.rotation_quaternion = pose[3:]
    for c in frame["cameras"]:
        camera = objects[c["name"]]
        camera.location = c["position_m"]
        camera.rotation_quaternion = Matrix(c["rotation_blender"]).to_quaternion()
    for name, item in frame["moves"].items():
        obj = objects[name]
        obj.location = item["pos"]
        obj.rotation_quaternion = item["quat"]
        if "_roller_" not in name:
            slot = obj.material_slots[0]
            slot.link = "OBJECT"
            slot.material = bpy.data.materials[item["material"]]
    for zone, state in frame["lines"].items():
        nodes = bpy.data.materials[zone + "_belt"].node_tree.nodes
        nodes["Travel"].inputs[1].default_value = (-state["phase"], 0, 0)
    bpy.context.view_layer.update()


def compare(frame):
    errors = {}
    for name, expected in zip(payload["names"], frame["bodies"], strict=True):
        matrix = objects["body/" + name].matrix_world
        pos = np.linalg.norm(np.array(matrix.translation) - expected[:3])
        q = np.array(matrix.to_quaternion())
        rot = min(np.linalg.norm(q - expected[3:]), np.linalg.norm(q + expected[3:]))
        errors[name] = [float(pos), float(rot * 2)]
    geometry = {}
    for name, pose in frame["geometry"].items():
        matrix = objects[name].matrix_world
        p = np.linalg.norm(np.array(matrix.translation) - pose[:3])
        r = np.max(abs(np.array(matrix.to_3x3()).ravel() - pose[3:]))
        geometry[name] = [float(p), float(r)]
    points = np.array(frame["landmarks"])
    cameras = {}
    for cam in frame["cameras"]:
        name = cam["name"]
        obj = objects[name]
        w, h = cam["resolution"]
        local = (points - np.array(cam["position_m"])) @ np.array(cam["rotation_RDF_to_world"])
        uvw = local @ np.array(cam["K"]).T
        xy = uvw[:, :2] / np.maximum(uvw[:, 2:], 1e-8)
        keep = (uvw[:, 2] > 0.02) & np.all((xy > 0) & (xy < [w, h]), axis=1)
        sample = points[keep][:32]
        if len(sample) == 0:
            # Thin industrial fields of view may contain no sampled geom centers.
            rays = np.array([[-0.11, 0.15, 0.6], [0.05, -0.08, 0.41], [0.0, 0.0, 0.25]])
            sample = rays @ np.array(cam["rotation_RDF_to_world"]).T + cam["position_m"]
            xy1 = rays @ np.array(cam["K"]).T
            expected = xy1[:, :2] / xy1[:, 2:]
        else:
            expected = xy[keep][:32]
        values = [world_to_camera_view(scene, obj, Vector(p)) for p in sample]
        delta = np.linalg.norm(
            np.array([[p.x * w, (1 - p.y) * h] for p in values]) - expected, axis=1
        )
        cameras[name] = dict(
            points=len(delta), max_px=float(delta.max()), mean_px=float(delta.mean())
        )
    bad = [n for n, (x, r) in errors.items() if max(x, r) > options["tolerance_m"]]
    bad += [n for n, c in cameras.items() if c["max_px"] > options["tolerance_px"]]
    bad += [n for n, (x, r) in geometry.items() if max(x, r) > options["tolerance_m"]]
    bad += [
        n
        for n, g in frame["moves"].items()
        if "_roller_" not in n and objects[n].active_material.name != g["material"]
    ]
    return dict(
        time_s=frame["time_s"],
        geometries=len(geometry),
        lines=frame["lines"],
        max_geom_position_m=max(v[0] for v in geometry.values()),
        max_geom_rotation_component=max(v[1] for v in geometry.values()),
        bodies=len(errors),
        max_position_m=max(v[0] for v in errors.values()),
        max_rotation_rad=max(v[1] for v in errors.values()),
        max_px=max(c["max_px"] for c in cameras.values()),
        mean_px=float(
            np.average(
                [c["mean_px"] for c in cameras.values()],
                weights=[c["points"] for c in cameras.values()],
            )
        ),
        failed=bad,
        cameras=cameras,
    )


def engine():
    if options["renderer"] == "eevee":
        scene.render.engine = "BLENDER_EEVEE"
        scene.eevee.taa_render_samples = options["samples"]
        return "EEVEE"
    scene.render.engine = "CYCLES"
    scene.cycles.samples = options["samples"]
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 6
    scene.cycles.diffuse_bounces = 3
    scene.cycles.sample_clamp_indirect = 5.0
    if not options["cpu"] and sys.platform == "darwin":
        prefs = bpy.context.preferences.addons["cycles"].preferences
        try:
            prefs.compute_device_type = "METAL"
            prefs.refresh_devices()
            for device in prefs.devices:
                device.use = device.type == "METAL"
            if any(d.use for d in prefs.devices):
                scene.cycles.device = "GPU"
                return "METAL"
        except (TypeError, RuntimeError):
            pass
    scene.cycles.device = "CPU"
    return "CPU"


temp = Path(sys.argv[-1])
payload = json.loads((temp / "manifest.json").read_text())
payload["arrays"] = temp / "mesh.npz"
options = payload["options"]
root = Path(payload["root"])
out = Path(options["out"])
identity = hashlib.sha256(
    json.dumps([payload["config"], payload["names"], payload["items"]]).encode()
).hexdigest()
if options["build"]:
    bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
objects = bpy.data.objects
if options["build"]:
    assemble(scene, payload, root)
    scene["assembly"] = identity
elif scene.get("assembly") != identity:
    raise ValueError("Rebuild the .blend with the same XML before applying a recording.")
scene.render.resolution_x, scene.render.resolution_y = map(int, options["resolution"].split("x"))
report = dict(
    version=bpy.app.version_string,
    renderer=options["renderer"],
    device=engine(),
    resolution=options["resolution"],
    samples=options["samples"],
    checks=[],
    renders=[],
)
for number, frame in enumerate(payload["frames"]):
    apply(frame)
    check = compare(frame)
    report["checks"].append(check)
    if check["failed"]:
        (out / "failed.json").write_text(json.dumps(check, indent=2))
        raise RuntimeError(check["failed"])
    scene.render.use_stamp_filename = False
    if options["build"]:
        # Keep the archive and packed image records portable.
        for screen in bpy.data.screens:
            for area in screen.areas:
                for space in area.spaces:
                    if space.type == "FILE_BROWSER" and space.params:
                        space.params.directory = b"/" * 256
                        space.params.directory = b"//"
        bpy.ops.file.pack_all()
        for image in bpy.data.images:
            if image.packed_files:
                path = "//../../" + Path(image.filepath).relative_to(root).as_posix()
                image.filepath_raw = path
                for resource in image.packed_files:
                    resource.filepath = path
        bpy.ops.wm.save_as_mainfile(filepath=options["blend"], compress=True, relative_remap=False)
        break
    if options["check_only"]:
        continue
    for name in options["views"]:
        scene.camera = objects[name]
        roof = bpy.data.collections.get("ROOF")
        if roof:
            roof.hide_render = name in ("factory_top", "factory_overview")
        filename = {"base": "robot_base_camera", "wrist": "robot_wrist_camera"}.get(name, name)
        if len(payload["frames"]) > 1:
            filename += f"_{number:05}"
        scene.render.filepath = str(out / (filename + ".png"))
        start = perf_counter()
        try:
            bpy.ops.render.render(write_still=True)
        except RuntimeError:
            if report["device"] != "METAL":
                raise
            scene.cycles.device = report["device"] = "CPU"
            bpy.ops.render.render(write_still=True)
        report["renders"].append(
            dict(name=name, time_s=frame["time_s"], seconds=perf_counter() - start)
        )
(out / ("build.json" if options["build"] else "alignment.json")).write_text(
    json.dumps(report, indent=2) + "\n"
)
print("Verified", len(report["checks"]), "snapshots on", report["device"])
