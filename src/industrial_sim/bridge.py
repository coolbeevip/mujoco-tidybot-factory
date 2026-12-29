"""Materialize MJCF geometry and time samples without loading MuJoCo in Blender."""

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

import mujoco as mj
import numpy as np

from .build import ROOT, SCENE
from .cameras import PAIRS, calibration
from .runtime import Factory


def items(m):
    for i in range(m.ngeom):
        g = m.geom(i)
        if m.geom_group[i] == 3 or m.geom_rgba[i, 3] == 0:
            continue
        mat = m.geom_matid[i]
        material = (
            m.material(mat).name
            if mat >= 0
            else (
                "rubber"
                if "pad" in g.name or "tire" in g.name
                else "steel"
                if "hub" in g.name
                else "arm"
            )
        )
        yield dict(
            name=g.name,
            id=i,
            body=int(m.geom_bodyid[i]),
            size=g.size.tolist(),
            kind=mj.mjtGeom(int(m.geom_type[i])).name[7:].lower(),
            mesh=int(m.geom_dataid[i]),
            material=material,
            pos=g.pos.tolist(),
            quat=g.quat.tolist(),
        )


def frame(env, width, height):
    m, d = env.model, env.data
    moves = {
        g["name"]: g
        for g in items(m)
        if any(s in g["name"] for s in ("_roller_", "_lamp_", "_sense_led_", "_run_led"))
    }
    return dict(
        time_s=float(d.time),
        lines=env.lines.state(),
        moves=moves,
        cameras=[calibration(env, i, width, height) for i in range(m.ncam)],
        bodies=np.column_stack((d.xpos, d.xquat)).tolist(),
        landmarks=d.geom_xpos[::7].tolist(),
        geometry={
            g["name"]: [*d.geom_xpos[g["id"]], *d.geom_xmat[g["id"]]]
            for g in items(m)
            if m.body_weldid[g["body"]] != 0 or g["name"] in moves or g["id"] % 31 == 0
        },
    )


def export(env, args, temp):
    m = env.model
    meshes = {}
    for i in range(m.nmesh):
        v, f, t = int(m.mesh_vertadr[i]), int(m.mesh_faceadr[i]), int(m.mesh_texcoordadr[i])
        meshes[f"v{i}"] = m.mesh_vert[v : v + m.mesh_vertnum[i]]
        meshes[f"f{i}"] = m.mesh_face[f : f + m.mesh_facenum[i]]
        if t >= 0:
            meshes[f"t{i}"] = m.mesh_texcoord[t + m.mesh_facetexcoord[f : f + m.mesh_facenum[i]]]
    np.savez(temp / "mesh.npz", **meshes)
    cfg = json.loads(env.xml_path.with_suffix(".json").read_text())["config"]
    data = dict(
        config=cfg,
        names=[m.body(i).name for i in range(m.nbody)],
        items=list(items(m)),
        root=str(ROOT),
        options=vars(args),
        frames=[],
    )
    w, h = map(int, args.resolution.split("x"))
    if args.replay:
        digest = hashlib.sha256(env.xml_path.read_bytes()).hexdigest()
        records = args.replay.read_text().splitlines()
        indices = range(0, len(records), args.stride) if args.frame is None else [args.frame]
        for i in indices:
            snap = json.loads(records[i])
            if snap.get("xml_sha256", digest) != digest:
                raise ValueError("Replay needs the XML used for recording.")
            env.restore(snap)
            data["frames"].append(frame(env, w, h))
    else:
        data["frames"].append(frame(env, w, h))
    if not data["frames"]:
        raise ValueError("Empty recording")
    (temp / "manifest.json").write_text(json.dumps(data, default=str, allow_nan=False))


def run(build):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--xml", type=Path, default=SCENE)
    p.add_argument("--key", default="line")
    p.add_argument("--blend", type=Path, default=ROOT / "scenes/blender/factory.blend")
    p.add_argument("--out", type=Path, default=ROOT / "outputs/blender")
    p.add_argument("--replay", type=Path)
    p.add_argument("--frame", type=int)
    p.add_argument("--stride", type=int, default=1)
    p.add_argument("--views", nargs="+", default=list(PAIRS))
    p.add_argument("--renderer", choices=["cycles", "eevee"], default="cycles")
    p.add_argument("--samples", type=int, default=24)
    p.add_argument("--resolution", default="1920x1080")
    p.add_argument("--cpu", action="store_true")
    p.add_argument("--check-only", action="store_true")
    p.add_argument("--tolerance-m", type=float, default=0.00002)
    p.add_argument("--tolerance-px", type=float, default=0.08)
    args = p.parse_args()
    args.out = args.out.resolve()
    args.out.mkdir(exist_ok=True, parents=True)
    args.blend = args.blend.resolve()
    args.blend.parent.mkdir(exist_ok=True, parents=True)
    args.build = build
    app = (
        os.getenv("BLENDER")
        or shutil.which("blender")
        or "/Applications/Blender.app/Contents/MacOS/Blender"
    )
    with tempfile.TemporaryDirectory() as name:
        export(Factory(args.xml, args.key), args, Path(name))
        cmd = [app, "--background", "--factory-startup"]
        if not build:
            cmd.append(str(args.blend))
        cmd.extend(
            ["--python-exit-code", "1", "--python", str(ROOT / "blender/factory.py"), "--", name]
        )
        subprocess.run(cmd, check=True)
