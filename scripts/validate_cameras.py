"""Check saved RGB, optical-axis depth and instance observations against MuJoCo."""

import argparse
import hashlib
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image

from industrial_sim import cameras
from industrial_sim.runtime import Factory


ROOT = Path(__file__).resolve().parents[1]


def ray_samples(env, camera, ids, depth):
    """Check pixel centres inside continuous surfaces against independent ray hits."""
    name = camera["name"]
    width, height = camera["resolution"]
    near, far = camera["clip_m"]
    k = np.asarray(camera["K"])
    rotation = np.asarray(camera["rotation_RDF_to_world"])
    eye = np.asarray(camera["position_m"])
    mask = cameras.options(name).geomgroup
    geom = np.zeros(1, dtype=np.int32)
    matched = 0
    attempted = 0
    errors = []
    within = 0
    for y in np.linspace(2, height - 3, 17, dtype=int):
        for x in np.linspace(2, width - 3, 23, dtype=int):
            expected = int(ids[y, x])
            if expected < 0 or not np.all(ids[y - 1 : y + 2, x - 1 : x + 2] == expected):
                continue
            attempted += 1
            vector = rotation @ [(x + 0.5 - k[0, 2]) / k[0, 0], (y + 0.5 - k[1, 2]) / k[1, 1], 1]
            length = np.linalg.norm(vector)
            hit = mj.mj_ray(
                env.model, env.data, eye + near * vector, vector / length, mask, True, -1, geom
            )
            if hit < 0 or geom[0] != expected:
                continue
            matched += 1
            # Renderer depth is Z, whereas a normalized spatial ray measures range.
            z = near + hit / length
            error = abs(z - float(depth[y, x]))
            errors.append(error)
            if z <= far and error <= 0.001 + 0.002 * z:
                within += 1
    return dict(
        ok=bool(matched >= 15 and matched >= 0.90 * attempted and within >= 0.95 * matched),
        sampled=attempted,
        geom_id_matches=matched,
        depth_matches=within,
        median_error_m=float(np.median(errors)) if errors else None,
        p95_error_m=float(np.percentile(errors, 95)) if errors else None,
        max_error_m=max(errors, default=None),
    )


def check_frame(env, folder, item):
    m, d = env.model, env.data
    name = item["name"]
    stem = cameras.ALIASES.get(name, name)
    w, h = item["resolution"]
    with Image.open(folder / f"{stem}.png") as image:
        rgb = np.asarray(image)
    with np.load(folder / "truth" / f"{stem}.npz", allow_pickle=False) as arrays:
        depth, ids, bodies = (arrays[n] for n in ("depth_m", "geom", "body"))
    if depth.shape != (h, w) or ids.shape != depth.shape or bodies.shape != ids.shape:
        raise ValueError(f"Unexpected depth or segmentation dimensions in {name}")
    i = m.camera(name).id
    f = 0.5 * h / np.tan(np.deg2rad(m.cam_fovy[i] / 2))
    rotation = d.cam_xmat[i].reshape(3, 3)
    near, far = m.stat.extent * np.array([m.vis.map.znear, m.vis.map.zfar])
    valid = ids >= 0
    checks = dict(
        rgb=bool(rgb.shape == (h, w, 3) and rgb.std() > 3),
        timestamp=abs(item["time_s"] - d.time) < 1e-9,
        pose=bool(
            np.allclose(item["position_m"], d.cam_xpos[i], rtol=0, atol=1e-8)
            and np.allclose(item["rotation_blender"], rotation, rtol=0, atol=1e-8)
            and np.allclose(
                item["rotation_RDF_to_world"], rotation @ np.diag((1, -1, -1)), rtol=0, atol=1e-8
            )
        ),
        projection=bool(
            np.allclose(item["K"], [[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]])
            and abs(item["fovy"] - m.cam_fovy[i]) < 1e-6
            and np.allclose(item["clip_m"], [near, far])
        ),
        depth=bool(
            np.isfinite(depth).all()
            and depth.min() >= near * 0.999
            and depth.max() <= far * 1.001
            and np.allclose(item["depth_range_m"], [depth.min(), depth.max()])
        ),
        instances=bool(
            valid.any()
            and ids.dtype.kind == "i"
            and bodies.dtype.kind == "i"
            and ids.min() >= -1
            and ids.max() < m.ngeom
            and np.array_equal(bodies[valid], m.geom_bodyid[ids[valid]])
            and (bodies[~valid] == -1).all()
            and np.array_equal(item["body_ids"], np.unique(bodies[valid]))
        ),
    )
    samples = ray_samples(env, item, ids, depth)
    return dict(
        ok=bool(all(checks.values()) and samples["ok"]),
        checks=checks,
        rays=samples,
        resolution_px=[w, h],
        visible_body_count=len(item["body_ids"]),
        depth_range_m=item["depth_range_m"],
    )


def validate(folder, xml, subset=False):
    env = Factory(xml)
    env.restore(json.loads((folder / "truth/snapshot.json").read_text()))
    registry = json.loads((folder / "truth/instances.json").read_text())
    frames = json.loads((folder / "calibration.json").read_text())
    model = env.model
    names = {model.camera(i).name for i in range(model.ncam)}
    ids = all(
        registry[kind] == [getattr(model, kind)(i).name for i in range(count)]
        for kind, count in (("geom", model.ngeom), ("body", model.nbody))
    )
    views = {name: check_frame(env, folder, item) for name, item in frames.items() if name in names}
    missing = sorted(names - frames.keys())
    unknown = sorted(frames.keys() - names)
    aligned = all(name == item["name"] for name, item in frames.items())
    return dict(
        ok=bool(
            views
            and ids
            and aligned
            and not unknown
            and (subset or not missing)
            and all(v["ok"] for v in views.values())
        ),
        xml_sha256=hashlib.sha256(xml.read_bytes()).hexdigest(),
        mujoco=mj.__version__,
        time_s=env.data.time,
        camera_count=model.ncam,
        subset=subset,
        missing=missing,
        unknown=unknown,
        registry_matches=ids,
        names_aligned=aligned,
        method="Pixel-centre rays on a 23 by 17 grid. Use 3 by 3 patches sharing one geom ID. "
        "Require at least 15 matching rays, at least 90% ID agreement and 95% of matched "
        "depths within 1 mm plus 0.2% of optical-axis depth.",
        views=views,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--folder", type=Path, default=ROOT / "outputs/native")
    parser.add_argument("--xml", type=Path, default=ROOT / "scenes/mujoco/scene.xml")
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/checks/cameras.json")
    parser.add_argument("--subset", action="store_true", help="Allow a partial set of camera files")
    args = parser.parse_args()
    report = validate(args.folder, args.xml, args.subset)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    for name, row in report["views"].items():
        samples = row["rays"]
        print(
            f"{name:24} {'PASS' if row['ok'] else 'FAIL'}   "
            f"{samples['depth_matches']:3d} / {samples['sampled']:3d} matched depth and ID"
        )
    if not report["ok"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
