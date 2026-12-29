"""PBR finishes in physical object coordinates, one Blender unit per metre."""

import bpy


def rgb(value):
    return tuple(
        ((v / 255 + 0.055) / 1.055) ** 2.4 if v > 10 else v / 3294.6 for v in bytes.fromhex(value)
    ) + (1,)


def make(name, values, root):
    color, metal, rough, *extra = values
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = rgb(color)
    mat.use_nodes = True
    tree = mat.node_tree
    shader = tree.nodes.get("Principled BSDF")

    def node(kind, x, y):
        n = tree.nodes.new("ShaderNode" + kind)
        n.location = (x, y)
        return n

    link = tree.links.new
    pins = shader.inputs
    pins["Base Color"].default_value = rgb(color)
    pins["Roughness"].default_value = rough
    pins["Metallic"].default_value = metal
    pins["IOR"].default_value = 1.47
    if len(extra) > 1:
        pins["Emission Color"].default_value = rgb(color)
        pins["Emission Strength"].default_value = extra[1]
    if name == "glass":
        pins["Base Color"].default_value = rgb("d9edf5")
        pins["Transmission Weight"].default_value = 0.96
        pins["Alpha"].default_value = 0.36
    if name.startswith("print_"):
        image = node("TexImage", -440, 280)
        image.image = bpy.data.images.load(
            str(root / "assets/native" / (name + ".png")), check_existing=True
        )
        link(image.outputs["Color"], pins["Base Color"])
        return mat
    if name in (
        "concrete",
        "wood",
        "silver",
        "steel",
        "arm",
        "blue",
        "rubber",
        "tidy_gray",
    ) or name.endswith("_belt"):
        tex = node("TexCoord", -1600, 0)
        scale = node("VectorMath", -1300, 0)
        scale.operation = "MULTIPLY"
        link(tex.outputs["Object"], scale.inputs[0])
        scale.inputs[1].default_value = {
            "silver": (30, 800, 600),
            "steel": (75, 450, 600),
            "concrete": (0.302, 0.302, 0.302),
            "wood": (0.8, 0.8, 0.8),
        }.get(name, (630, 630, 630))
        if name.endswith("_belt"):
            motion = node("VectorMath", -1450, 250)
            motion.name = "Travel"
            motion.operation = "ADD"
            link(tex.outputs["Object"], motion.inputs[0])
            link(motion.outputs[0], scale.inputs[0])
        noise = node("TexNoise", -910, -400)
        noise.inputs["Scale"].default_value = 1.0
        noise.inputs["Detail"].default_value = 2.0
        link(scale.outputs[0], noise.inputs[0])
        bump = node("Bump", -350, -380)
        bump.inputs["Strength"].default_value = 0.24
        bump.inputs["Distance"].default_value = 0.00014
        link(noise.outputs["Fac"], bump.inputs["Height"])
        link(bump.outputs["Normal"], pins["Normal"])
        if name in ("steel", "silver"):
            if "Anisotropic IOR Level" in pins:
                pins["Anisotropic IOR Level"].default_value = 0.38
        if name in ("concrete", "wood"):

            def texture(file, y):
                img = node("TexImage", -900, y)
                img.image = bpy.data.images.load(
                    str(root / "assets/materials" / name / (file + ".jpg")), check_existing=True
                )
                if file != "color":
                    img.image.colorspace_settings.name = "Non-Color"
                img.projection = "BOX"
                link(scale.outputs[0], img.inputs["Vector"])
                return img.outputs[0]

            tint = node("MixRGB", -490, 650)
            tint.blend_type = "MULTIPLY"
            tint.inputs[0].default_value = 1.0
            tint.inputs[2].default_value = (
                (0.285, 0.337, 0.416, 1) if name == "concrete" else (1, 1, 1, 1)
            )
            link(texture("color", 740), tint.inputs[1])
            link(tint.outputs[0], pins["Base Color"])
            gr = node("MapRange", -460, 350)
            gr.inputs["To Min"].default_value = rough - 0.13
            gr.inputs["To Max"].default_value = rough + 0.09
            link(texture("roughness", 390), gr.inputs[0])
            link(gr.outputs[0], pins["Roughness"])
            bump.inputs["Distance"].default_value = 0.0018
            link(texture("normal", 30), bump.inputs["Height"])
            if name == "concrete":
                # Coating roughness varies over decimetres and with fine aggregate.
                grain = node("TexNoise", -940, -780)
                grain.inputs["Scale"].default_value = 34
                grain.inputs["Detail"].default_value = 6
                grain.inputs["Roughness"].default_value = 0.72
                link(tex.outputs["Object"], grain.inputs[0])
                roughen = node("MapRange", -600, -810)
                roughen.inputs["To Min"].default_value = 0.06
                roughen.inputs["To Max"].default_value = 0.40
                link(grain.outputs["Fac"], roughen.inputs[0])
                link(roughen.outputs[0], pins["Coat Roughness"])
                speckle = node("Bump", -230, -780)
                speckle.inputs["Strength"].default_value = 0.22
                speckle.inputs["Distance"].default_value = 0.002
                link(grain.outputs["Fac"], speckle.inputs["Height"])
                link(speckle.outputs["Normal"], pins["Coat Normal"])
            pins["Coat Weight"].default_value = 0.36 if name == "concrete" else 0.05
            pins["Coat Roughness"].default_value = 0.192
        if name.endswith("_belt"):
            tex_map = node("VectorMath", -1160, 400)
            tex_map.operation = "SCALE"
            tex_map.inputs["Scale"].default_value = 0.004
            link(scale.outputs[0], tex_map.inputs[0])
            image = node("TexImage", -900, 410)
            image.image = bpy.data.images.load(
                str(root / "assets/native/belt.png"), check_existing=True
            )
            link(tex_map.outputs[0], image.inputs[0])
            link(image.outputs[0], bump.inputs["Height"])
            bump.inputs["Distance"].default_value = 0.00036
            bump.inputs["Strength"].default_value = 0.6
            cloth = node("MixRGB", -420, 480)
            cloth.blend_type = "MULTIPLY"
            cloth.inputs[0].default_value = 0.82
            cloth.inputs[1].default_value = rgb("294b4b")
            link(image.outputs[0], cloth.inputs[2])
            link(cloth.outputs[0], pins["Base Color"])
    return mat


def palette(cfg, items, root):
    materials = cfg["palette"].copy()
    materials.update(
        arm=["d3d4d2", 0.26, 0.29],
        tidy_gray=["525362", 0.39, 0.32],
        tidy_dark_gray=["383b42", 0.43, 0.37],
        tidy_black=["17171b", 0.12, 0.36],
        tidy_silicone=["27272b", 0.04, 0.67],
        tidy_metal=["a8acb0", 0.8, 0.27],
    )
    materials["tidy_2f85/gray"] = ["4d5053", 0.45, 0.35]
    materials["tidy_2f85/black"] = ["1f2023", 0.26, 0.38]
    for g in items:
        if g["material"].startswith("print_"):
            materials[g["material"]] = ["ffffff", 0.06, 0.44]
    for key, row in cfg["stations"].items():
        if row[0] == "line":
            materials[key + "_belt"] = materials["belt"]
    for name, values in materials.items():
        mat = make(name, values, root)
        mat.use_fake_user = True
