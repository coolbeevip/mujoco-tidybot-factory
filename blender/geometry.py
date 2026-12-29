"""Build editable station collections with shared, bevelled SI-scale meshes."""

import math
import bpy
import bmesh
import numpy as np
from mathutils import Vector
from surfaces import palette


def shape(item, assets, quality):
    kind, index = item["kind"], item["mesh"]
    x, y, z = item["size"]
    mesh = bpy.data.meshes.new(item["name"])
    if kind == "mesh":
        mesh.from_pydata(assets[f"v{index}"].tolist(), [], assets[f"f{index}"].tolist())
        if f"t{index}" in assets:
            tex = mesh.uv_layers.new()
            coords = assets[f"t{index}"].reshape(-1, 2)
            coords[:, 1] = 1 - coords[:, 1]
            tex.data.foreach_set("uv", coords.ravel())
        else:
            mesh.polygons.foreach_set("use_smooth", np.ones(len(mesh.polygons), dtype=bool))
            mesh.set_sharp_from_angle(angle=math.radians(38))
    else:
        bm = bmesh.new()
        if kind == "box":
            bmesh.ops.create_cube(bm, size=2.0)
            bmesh.ops.scale(bm, vec=(x, y, z), verts=list(bm.verts))
            fillet = min(min(x, y, z) * 0.28, 0.004 if item["material"] == "blue" else 0.0022)
        elif kind == "cylinder":
            segments = {"low": 16, "balanced": 36, "high": 64}[quality]
            bmesh.ops.create_cone(
                bm,
                cap_ends=True,
                cap_tris=False,
                segments=segments,
                radius1=x,
                radius2=x,
                depth=y * 2,
            )
            fillet = min(x * 0.10, y * 0.2, 0.0016)
        elif kind == "sphere":
            bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=16, radius=x)
            fillet = 0.0
        else:
            raise ValueError(item)
        if quality != "low" and fillet > 0.00012:
            edges = [e for e in bm.edges if e.calc_face_angle(0.0) > 0.65]
            bmesh.ops.bevel(
                bm,
                geom=edges,
                offset=fillet,
                segments=4 if quality == "high" else 3,
                affect="EDGES",
                clamp_overlap=True,
            )
        for face in bm.faces:
            face.smooth = kind == "sphere" or (kind == "cylinder" and abs(face.normal.z) < 0.001)
        bm.to_mesh(mesh)
        bm.free()
    mesh.update()
    return mesh


def add(name, data, group):
    obj = bpy.data.objects.new(name, data)
    group.objects.link(obj)
    obj.rotation_mode = "QUATERNION"
    return obj


def hardware(parent):
    """Fasteners sit on the Gen3 adapter and removable chassis panels."""
    group = parent.users_collection[0]

    def fitting(name, pos, radius, depth, mat, angle=0.0, segments=32):
        mesh = bpy.data.meshes.new(name)
        bm = bmesh.new()
        bmesh.ops.create_cone(
            bm,
            cap_ends=True,
            cap_tris=False,
            segments=segments,
            radius1=radius,
            radius2=radius,
            depth=depth,
        )
        bm.to_mesh(mesh)
        bm.free()
        mesh.materials.append(bpy.data.materials[mat])
        obj = add(name, mesh, group)
        obj.parent = parent
        obj.location = pos
        obj.rotation_mode = "XYZ"
        obj.rotation_euler.x = angle

    for side in (-1, 1):
        for x in (-0.056, 0.056):
            for y in (0.096, 0.149):
                fitting("Washer", (x, y * side, 0.3359), 0.009, 0.0018, "steel")
                fitting("Socket cap", (x, y * side, 0.3392), 0.006, 0.005, "silver", segments=6)
                fitting("Socket", (x, y * side, 0.3418), 0.003, 0.00025, "dark", segments=6)
        for x in (-0.154, 0.154):
            for z in (0.115, 0.291):
                fitting("Panel ferrule", (x, side * 0.2302, z), 0.008, 0.0014, "steel", math.pi / 2)
                fitting(
                    "Panel fastener", (x, side * 0.231, z), 0.005, 0.001, "tidy_black", math.pi / 2, 6
                )
        for i in range(8):
            fitting(
                "Vent",
                (0, side * 0.2302, 0.112 + 0.011 * i),
                0.0024,
                0.0015,
                "tidy_black",
                math.pi / 2,
            )


def lighting(scene, group, cfg):
    lights = cfg["lights"]
    scene.world = bpy.data.worlds.new("Daylight")
    scene.world.use_nodes = True
    bg = scene.world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.71, 0.83, 1.0, 1)
    bg.inputs["Strength"].default_value = lights["world"]

    def area(name, pos, direction, sizes, power, color):
        data = bpy.data.lights.new(name, "AREA")
        data.energy, data.color = power, color
        data.shape = "RECTANGLE"
        data.size, data.size_y = sizes
        lamp = add(name, data, group)
        lamp.location = pos
        lamp.rotation_quaternion = Vector(direction).to_track_quat("-Z", "Y")

    w, d, h = cfg["size"]
    for x in [-7.2, -3.65, 0, 3.65, 7.2]:
        for y in [-5, -2.5, 0, 2.5, 5]:
            area(
                "Strip",
                (x, y, h - 1.13),
                (0, 0, -1),
                (0.295, 1.58),
                lights["ceiling_watts"] * 0.60,
                (1, 0.94, 0.88),
            )
    for sign in (-1, 1):
        for y in [-4.5, 0, 4.5]:
            area(
                "Window",
                (sign * (w / 2 - 0.21), y, 3.56),
                (-sign, 0, -0.52),
                (3.8, 2.04),
                lights["window_watts"] * 1.17 * (1 if sign < 0 else 0.56),
                (0.81, 0.9, 1.0),
            )
    if "C01" in cfg["stations"]:
        _, x, y, *_ = cfg["stations"]["C01"]
        area("Mill light", (x, y - 0.51, 1.97), (0, 0, -1), (0.53, 0.11), 8.0, (0.8, 0.92, 1.0))


def assemble(scene, manifest, folder):
    root, cfg = folder, manifest["config"]
    groups, cache = {}, {}

    def group(name):
        if name not in groups:
            groups[name] = bpy.data.collections.new(name)
            scene.collection.children.link(groups[name])
        return groups[name]

    palette(cfg, manifest["items"], root)
    bodies = []
    for i, name in enumerate(manifest["names"]):
        zone = name.split("_")[0]
        if zone not in cfg["stations"] and zone not in ("R01", "ROOF", "world"):
            zone = "TidyBot" if not name.startswith("bay") else "Markings"
        o = add("body/" + name, None, group(zone))
        o.empty_display_size = 0.045
        o["instance_id"] = i
        bodies.append(o)
    with np.load(manifest["arrays"]) as assets:
        for item in manifest["items"]:
            name = item["name"]
            parent = bodies[item["body"]]
            material = item["material"]
            if material == "belt":
                material = name[:3] + "_belt"
            key = item["kind"], item["mesh"], tuple(item["size"]), material
            if key not in cache:
                mesh = shape(item, assets, cfg["quality"])
                mesh.materials.append(bpy.data.materials[material])
                cache[key] = mesh
            obj = add(name, cache[key], parent.users_collection[0])
            obj["geom_id"] = item["id"]
            obj.parent = parent
            obj.location = item["pos"]
            obj.rotation_quaternion = item["quat"]
            # Separate coincident paint layers at lane and dock intersections.
            if item["kind"] == "box" and item["size"][2] < 0.0003:
                obj.location.z += 1e-6 * (item["id"] % 13)
    for c in manifest["frames"][0]["cameras"]:
        data = bpy.data.cameras.new(c["name"])
        data.sensor_fit = "VERTICAL"
        data.sensor_height = 32
        data.lens = 16 / math.tan(math.radians(c["fovy"] * 0.5))
        data.clip_start, data.clip_end = c["clip_m"]
        add(c["name"], data, group("Cameras"))
    if cfg["quality"] != "low":
        hardware(bpy.data.objects["body/base_link"])
    lighting(scene, group("Illumination"), cfg)
    scene.camera = bpy.data.objects["robot_hero"]
    scene.unit_settings.system = "METRIC"
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.view_settings.exposure = cfg["lights"]["exposure"] - 1.15
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.resolution_percentage = 100
    scene.render.use_persistent_data = True
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                space = area.spaces.active
                space.region_3d.view_perspective = "CAMERA"
                space.overlay.show_overlays = False
                space.shading.color_type = "MATERIAL"
                space.shading.show_cavity = True
