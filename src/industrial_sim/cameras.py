"""Capture clean observations and separate instance labels at one simulation time."""

import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image

ALIASES = {"base": "robot_base_camera", "wrist": "robot_wrist_camera"}
OPEN = ("factory_top", "factory_overview")
PAIRS = ("robot_hero", "factory_overview", "factory_eye_level", "base", "wrist", "input_conveyor")


def calibration(env, index, w, h):
    m, d = env.model, env.data
    fovy = float(m.cam_fovy[index])
    f = h * 0.5 / math.tan(math.radians(fovy / 2))
    rotation = d.cam_xmat[index].reshape(3, 3)
    return dict(
        name=m.camera(index).name,
        time_s=float(d.time),
        resolution=[w, h],
        position_m=d.cam_xpos[index].tolist(),
        rotation_blender=rotation.tolist(),
        rotation_RDF_to_world=(rotation @ np.diag([1, -1, -1])).tolist(),
        K=[[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]],
        fovy=fovy,
        clip_m=[x * m.stat.extent for x in (m.vis.map.znear, m.vis.map.zfar)],
    )


def options(name):
    opt = mj.MjvOption()
    opt.geomgroup[3] = 0
    opt.geomgroup[4] = int(name not in OPEN)
    opt.sitegroup[:] = 0
    opt.flags[mj.mjtVisFlag.mjVIS_RANGEFINDER] = 0
    return opt


def capture(env, out, width, height, views=None, truth=True):
    m, d = env.model, env.data
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    gt = out / "truth"
    if truth:
        gt.mkdir(exist_ok=True)
    records = {}
    with mj.Renderer(m, height, width, max_geom=m.ngeom + 200) as renderer:
        for name in views or [m.camera(i).name for i in range(m.ncam)]:
            cam = calibration(env, m.camera(name).id, width, height)
            renderer.update_scene(d, camera=name, scene_option=options(name))
            rgb = renderer.render()
            stem = ALIASES.get(name, name)
            Image.fromarray(rgb).save(out / (stem + ".png"))
            if rgb.std() < 3:
                raise ValueError(f"Image has no contrast in {name}")
            if truth:
                renderer.enable_depth_rendering()
                z = renderer.render().copy()
                renderer.disable_depth_rendering()
                renderer.enable_segmentation_rendering()
                raw = renderer.render()
                renderer.disable_segmentation_rendering()
                valid = (raw[:, :, 1] == int(mj.mjtObj.mjOBJ_GEOM)) & (raw[:, :, 0] >= 0)
                if not valid.any() or not np.all(np.isfinite(z)) or z.min() <= 0:
                    raise ValueError(f"Invalid range or ID buffer in {name}")
                geom = np.where(valid, raw[:, :, 0], -1)
                ids = np.where(valid, m.geom_bodyid[geom], -1)
                cam.update(
                    depth_range_m=[float(z.min()), float(z.max())],
                    body_ids=np.unique(ids[valid]).tolist(),
                )
                np.savez_compressed(gt / (stem + ".npz"), depth_m=z, geom=geom, body=ids)
            records[name] = cam
            print(name, round(float(rgb.mean()), 1), flush=True)
    (out / "calibration.json").write_text(json.dumps(records, indent=2) + "\n")
    if truth:
        registry = {
            key: [getattr(m, key)(i).name for i in range(getattr(m, "n" + key))]
            for key in ("body", "geom")
        }
        (gt / "instances.json").write_text(json.dumps(registry, indent=2) + "\n")
        (gt / "snapshot.json").write_text(json.dumps(env.snapshot()) + "\n")
    return records
