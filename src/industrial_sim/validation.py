"""Reproducible acceptance checks for the static robot and active factory equipment."""

import argparse
import hashlib
import json
import os
import platform
import subprocess
import sys
from itertools import product
from pathlib import Path
from time import perf_counter
from uuid import uuid4
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from . import cameras, layout, parts, robot
from .runtime import Factory


ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "scenes" / "mujoco" / "scene.xml"
CHECKS = ROOT / "outputs" / "checks" / "physics.json"
CONTRACT = SCENE.with_name("training_contract.json")


def _host():
    host = dict(
        os=platform.platform(),
        architecture=platform.machine(),
        cpu_count=os.cpu_count(),
        python=platform.python_version(),
        mujoco=mj.__version__,
        numpy=np.__version__,
    )
    if sys.platform == "darwin":
        for field, key in (("cpu", "machdep.cpu.brand_string"), ("ram_bytes", "hw.memsize")):
            info = subprocess.run(["sysctl", "-n", key], capture_output=True, text=True)
            if info.returncode == 0:
                host[field] = info.stdout.strip()
    return host


def _dependencies(path):
    """Hash the generated model and every referenced resource, including nested XML."""
    digest = {}

    def visit(file):
        file = file.resolve()
        rel = str(file.relative_to(ROOT))
        if rel in digest:
            return
        with file.open("rb") as stream:
            digest[rel] = hashlib.file_digest(stream, "sha256").hexdigest()
        if file.suffix == ".xml":
            xml = ET.parse(file)
            compiler = xml.find("compiler")
            settings = {} if compiler is None else compiler.attrib
            for node in xml.iter():
                if "file" in node.attrib:
                    folder = {"mesh": "meshdir", "texture": "texturedir"}.get(node.tag)
                    prefix = settings.get(folder, settings.get("assetdir", "")) if folder else ""
                    visit(file.parent / prefix / node.get("file"))

    visit(path)
    visit(ROOT / "configs" / "factory.json")
    visit(ROOT / "configs" / "materials.json")
    return digest


def _write(path, obj):
    path.parent.mkdir(exist_ok=True, parents=True)
    path.write_text(json.dumps(obj, indent=2, allow_nan=False, ensure_ascii=False) + "\n")


def _penetration(data):
    return max(0.0, -float(data.contact.dist.min())) if data.ncon else 0.0


def _robot_indices(model):
    """One scalar address per robot axis, excluding the equipment and free parts."""
    return np.asarray(
        [
            i
            for i in range(model.njnt)
            if model.jnt_type[i] in (int(mj.mjtJoint.mjJNT_HINGE), int(mj.mjtJoint.mjJNT_SLIDE))
            and not model.joint(i).name.startswith(("B01_", "B02_", "C01_"))
        ],
        dtype=int,
    )


def _keyframes(env):
    result = {}
    m, d = env.model, env.data
    axes = _robot_indices(m)
    addresses = m.jnt_qposadr[axes]
    for i in range(m.nkey):
        key = m.key(i).name
        env.reset(key)
        q = d.qpos.copy()
        bounded = np.flatnonzero(m.jnt_limited & (m.jnt_type >= int(mj.mjtJoint.mjJNT_SLIDE)))
        limits = m.jnt_range[bounded]
        angles = q[m.jnt_qposadr[bounded]]
        bad = (angles < limits[:, 0] - 1e-6) | (angles > limits[:, 1] + 1e-6)
        controls = np.flatnonzero(m.actuator_ctrllimited)
        ranges = m.actuator_ctrlrange[controls]
        outside = (d.ctrl[controls] < ranges[:, 0]) | (d.ctrl[controls] > ranges[:, 1])
        tcp = d.site("pinch_site").xpos.copy()
        pads = robot.pad_tip(d)
        worst = _penetration(d)
        contacts = [
            (m.geom(int(c.geom1)).name, m.geom(int(c.geom2)).name)
            for c in d.contact
            if c.dist < -1e-5
        ]
        n = round(1 / m.opt.timestep)
        env.step(n)
        drift = float(np.abs(q[addresses] - d.qpos[addresses]).max(initial=0))
        final_depth = _penetration(d)
        result[key] = dict(
            ok=bool(
                not np.any(bad)
                and not np.any(outside)
                and worst < 0.0005
                and drift < 0.02
                and final_depth < 0.002
            ),
            violations=[m.joint(int(j)).name for j in bounded[bad]],
            control_violations=[m.actuator(int(j)).name for j in controls[outside]],
            pinch_site_m=tcp.tolist(),
            distal_pad_midpoint_m=pads.tolist(),
            tcp_drift_at_1s_m=float(np.linalg.norm(tcp - d.site("pinch_site").xpos)),
            initial_contacts=contacts[:16],
            initial_depth_m=worst,
            after_1s_depth_m=final_depth,
            robot_peak_axis_change_at_1s=drift,
            steps=n,
            warnings=d.warning.number.tolist(),
        )
    needed = {"line", "aisle", "bench", "charging", "extended", "stowed"}
    return dict(
        ok=bool(axes.size and needed <= result.keys() and all(row["ok"] for row in result.values())),
        poses=result,
    )


def _visibility(env, name, target, resolution):
    """Frustum and single-ray test for the actual capture aspect ratio."""
    m, d = env.model, env.data
    i = m.camera(name).id
    cam = cameras.calibration(env, i, *resolution)
    direction = target - d.cam_xpos[i]
    x, y, z = direction @ np.asarray(cam["rotation_RDF_to_world"])
    near, far = cam["clip_m"]
    angle = np.tan(np.deg2rad(cam["fovy"] / 2))
    if not (
        near < z < far and abs(y) < z * angle and abs(x) < z * angle * resolution[0] / resolution[1]
    ):
        return "out_of_frame"
    length = np.linalg.norm(direction)
    hit = np.array([-1], dtype=np.int32)
    ray = mj.mj_ray(
        m,
        d,
        d.cam_xpos[i],
        direction / length,
        cameras.options(name).geomgroup,
        True,
        int(m.cam_bodyid[i]),
        hit,
    )
    if 0 < ray < length - 0.003:
        return "blocked_by_" + m.geom(int(hit[0])).name
    return "clear"


def _docks(env, registry, resolution):
    """Evaluate static snapshots only. A blocked sample does not prove unreachability."""
    m, d = env.model, env.data
    base = [int(m.joint(name).qposadr[0]) for name in robot.BASE]
    indices = [m.joint(name).id for name in robot.ARM]
    arm = m.jnt_qposadr[indices]
    limits = m.jnt_range[indices]
    robot_geoms = m.body_rootid[m.geom_bodyid] == m.body("base_link").id

    def contacts():
        return sorted(
            {
                m.geom(int(i)).name
                for c in d.contact
                if c.dist < -1e-5 and robot_geoms[c.geom].any()
                for i in c.geom
            }
        )

    docks = {}
    for zone, entry in registry.items():
        env.reset("stowed")
        dock = entry["dock"]
        d.qpos[base] = dock
        mj.mj_fwdPosition(m, d)
        target = np.array(entry["operation_world_m"], dtype=float)
        offset = 0.060
        if zone in env.lines.ids:
            target = d.body(zone + "_part_00").xpos.copy()
            target[2] += parts.describe(parts.LOADOUT[zone][0])["size_m"][2] / 2
            offset = 0.020
        blocking = contacts()
        row = dict(
            stowed_clear=not blocking,
            stowed_contacts=blocking,
            target_m=target.tolist(),
            stowed_base_visibility=_visibility(env, "base", target, resolution),
        )
        docks[zone] = row
        if zone == "F01":
            continue
        if zone == "C01":
            d.joint("C01_door_slide").qpos[0] = 0.96
        goal = target + [0, 0, offset]
        distance = np.linalg.norm(goal[:2] - dock[:2])
        row.update(approach_m=goal.tolist(), geometric=False, collision_free=False)
        for tilt in (0.22, 0.36, 0.56, 0.75, 0.92, 1.1, 1.3, 1.45):
            try:
                sample = np.asarray(robot._reach(distance, goal[2], tilt))
            except ValueError:
                continue
            if np.any(m.jnt_limited[indices] & ((sample < limits[:, 0]) | (sample > limits[:, 1]))):
                continue
            d.qpos[arm] = sample
            mj.mj_fwdPosition(m, d)
            error = float(np.linalg.norm(robot.pad_tip(d) - goal))
            if error > 0.001:
                continue
            blocked = contacts()
            if blocked and row["collision_free"]:
                continue
            row.update(
                geometric=True,
                collision_free=not blocked,
                contacts=blocked,
                arm_rad=sample.tolist(),
                pad_error_m=error,
                tilt_rad=tilt,
                pinch_site_m=d.site("pinch_site").xpos.tolist(),
                wrist_visibility=_visibility(env, "wrist", target, resolution),
            )
            if not blocked and row["wrist_visibility"] == "clear":
                break
        if not row["collision_free"] and entry["category"] in ("cart", "reject"):
            # Retain the original outcome and test a second, higher observation.
            high = goal + [0.0, 0.0, 0.15]
            for tilt in (0.22, 0.56, 0.75, 0.92, 1.1, 1.3):
                try:
                    sample = np.asarray(robot._reach(distance, high[2], tilt))
                except ValueError:
                    continue
                if np.any(
                    m.jnt_limited[indices] & ((sample < limits[:, 0]) | (sample > limits[:, 1]))
                ):
                    continue
                d.qpos[arm] = sample
                mj.mj_fwdPosition(m, d)
                if not contacts() and np.linalg.norm(robot.pad_tip(d) - high) < 0.001:
                    row["clear_upper_observation"] = dict(
                        goal_m=high.tolist(), arm_rad=sample.tolist()
                    )
                    break
    return dict(
        ok=all(row["stowed_clear"] for row in docks.values()),
        scope="Static TidyBot at each dock. Elbow-up open fingers approach 60 mm above "
        "the operation point or 20 mm above stock. C01 door open. F01 dock only. "
        "Visibility is one ray to the point. No motion or grasp is evaluated.",
        stowed_clear=sum(row["stowed_clear"] for row in docks.values()),
        geometric=sum(row.get("geometric", False) for row in docks.values()),
        collision_free=sum(row.get("collision_free", False) for row in docks.values()),
        stations=docks,
    )


def _drop(env, registry, into_bin):
    """Initialize a blank above a support. No forces or pose writes during the fall."""
    env.reset("aisle")
    m, d = env.model, env.data
    name = "B01_part_03"
    joint = d.joint(name + "_free")
    size = np.asarray(parts.describe("carton")["size_m"])
    if into_bin:
        zone = "E02"
        region = registry[zone]["interaction_regions"][0]
        support = np.array(region["world_m"])
        sides = np.array(region["size_m"])
    else:
        zone = "H01"
        table = d.geom("H01_counter")
        support = table.xpos.copy()
        support[2] += m.geom("H01_counter").size[2]
        sides = np.r_[m.geom("H01_counter").size[:2] * 2, 0.50]
    joint.qpos[:] = [*support[:2], support[2] + 0.43 + size[2] / 2, 1, 0, 0, 0]
    joint.qvel[:] = 0
    mj.mj_forward(m, d)
    start = float(joint.qpos[2])
    env.step(round(0.1 / m.opt.timestep))
    distance = start - float(joint.qpos[2])
    expected = abs(m.opt.gravity[2]) * 0.1**2 / 2
    env.step(round(1.20 / m.opt.timestep))
    part = d.body(name)
    corners = np.array(list(product((-1, 1), repeat=3))) * size / 2
    world = corners @ part.xmat.reshape(3, 3).T + part.xpos
    local = (world - support) @ d.body(zone).xmat.reshape(3, 3)
    clear_xy = sides[:2] / 2 - np.abs(local[:, :2]).max(axis=0)
    low = float(local[:, 2].min())
    high = float(local[:, 2].max())
    touching = []
    for contact in d.contact:
        a, b = map(int, contact.geom)
        if m.geom_bodyid[b] == part.id:
            a, b = b, a
        if m.geom_bodyid[a] == part.id and m.geom(b).name.startswith(zone + "_"):
            touching.append(m.geom(b).name)
    max_velocity = float(np.abs(joint.qvel).max())
    contained = bool((clear_xy > 0).all() and abs(low) < 0.001 and high < sides[2])
    return dict(
        ok=bool(contained and touching and max_velocity < 0.002 and abs(distance - expected) < 0.002),
        part=name,
        support=sorted(set(touching)),
        free_fall_100ms_m=distance,
        expected_100ms_m=expected,
        min_xy_clearance_m=clear_xy.tolist(),
        corner_z_range_above_floor_m=[low, high],
        bounds_m=sides.tolist(),
        all_eight_corners_inside=contained,
        settled_max_velocity=max_velocity,
    )


def _line_test(env, zone):
    env.reset("aisle")
    m, d, line = env.model, env.data, env.lines
    axis = d.body(zone).xmat.reshape(3, 3)[:, 0].copy()
    stop = float(d.geom(zone + "_stop").xpos @ axis)
    leading = d.body(zone + "_part_00")
    second = d.joint(zone + "_part_01_free")
    initial = float(leading.xpos @ axis)
    line.set_speed(zone, 0.1)
    first = line.feed(zone)
    blocked = not line.feed(zone)
    line.set_auto(zone, True)
    stop_id = m.geom(zone + "_stop").id
    contacted = 0
    for _ in range(round(1 / m.opt.timestep)):
        env.step()
        contacted += int((d.contact.geom == stop_id).any())
    measured = float(second.qvel[:3] @ axis)
    detected = line.state()[zone]["detected"]
    held = float(leading.xpos @ axis)
    line.set_speed(zone, 0.0)
    pos = second.qpos[:3].copy()
    env.step(round(0.25 / m.opt.timestep))
    slip = float((second.qpos[:3] - pos) @ axis)
    stopped = float(np.linalg.norm(second.qvel[:3]))
    line.set_gate(zone, False)
    env.step(round(0.35 / m.opt.timestep))
    travel = float(d.joint(zone + "_gate_slide").qpos[0])
    line.set_speed(zone, 0.20)
    env.step(round(0.50 / m.opt.timestep))
    fast = float(second.qvel[:3] @ axis)
    cleared = float(leading.xpos @ axis) - stop
    env.step(round(1.5 / m.opt.timestep))
    floor = float(leading.xpos[2])
    settled = leading.xpos.copy()
    line.set_speed(zone, 0.27)
    env.step(round(0.4 / m.opt.timestep))
    drift = float(np.linalg.norm(leading.xpos - settled))
    checks = dict(
        feed=first and blocked and line.state()[zone]["fed"] == 2,
        transport=abs(measured - 0.1) < 0.01 and abs(fast - 0.20) < 0.015,
        hold=detected and 0.02 < held - initial and 0 < stop - held < 0.07 and contacted > 5,
        coast=0 < slip < 0.03 and stopped < 0.005,
        release=travel > 0.06 and cleared > 0.005,
        left_surface=floor < 0.12 and drift < 0.01,
    )
    return dict(
        ok=bool(all(checks.values())),
        checks=checks,
        measured_m_s=[measured, fast],
        speed_after_stop_m_s=stopped,
        blade_contact_steps=contacted,
        slip_after_stop_m=slip,
        advance_to_stop_m=held - initial,
        clearance_to_blade_m=stop - held,
        blade_travel_m=travel,
        downstream_progress_m=cleared,
        discharged_height_m=floor,
        discharged_drift_m=drift,
        line_state=line.state()[zone],
    )


def _powered_hold(env, speed):
    """Observe both leading parts for one second after approach and initial impact."""
    env.reset("line")
    m, d = env.model, env.data
    n = round(1 / m.opt.timestep)
    for zone in env.lines.ids:
        env.lines.set_speed(zone, speed)
    env.step(n)
    targets = {}
    for zone in env.lines.ids:
        name = zone + "_part_00"
        targets[zone] = (
            m.body(name).id, d.joint(name + "_free"),
            m.geom(zone + "_belt").id, m.geom(zone + "_stop").id,
        )
    samples = {zone: [] for zone in targets}
    for _ in range(n):
        env.step()
        contacts = d.contact
        pairs = contacts.geom[(contacts.efc_address >= 0) & (contacts.dist <= 0)]
        bodies = m.geom_bodyid[pairs]
        for zone, (body, joint, belt, stop) in targets.items():
            touching = pairs[(bodies == body).any(axis=1)]
            samples[zone].append((*joint.qpos[:3], joint.qvel[2], belt in touching, stop in touching))
    results = {}
    for zone, rows in samples.items():
        values = np.asarray(rows)
        span = np.ptp(values[:, :3], axis=0)
        rms = float(np.sqrt(np.mean(values[:, 3] ** 2)))
        support, blocked = values[:, 4:].mean(axis=0)
        results[zone] = dict(
            ok=bool(span.max() <= .0001 and rms <= .001 and min(support, blocked) >= .99),
            span_xyz_m=span.tolist(), vertical_rms_m_s=rms,
            belt_fraction=float(support), stop_fraction=float(blocked),
        )
    return dict(ok=all(row["ok"] for row in results.values()), speed_m_s=speed,
                timestep_s=m.opt.timestep, samples=n, lines=results)


def _door_test(env):
    env.reset("aisle")
    travel = []
    for opened in (True, False):
        env.door(opened)
        env.step(round(2.5 / env.model.opt.timestep))
        travel.append(float(env.data.joint("C01_door_slide").qpos[0]))
    return dict(ok=bool(np.allclose(travel, [0.96, 0], atol=0.003)), end_positions_m=travel)


def _burn_in(env):
    """Two moving belts with the gates engaged. Sample contacts at 25 Hz."""
    m, d = env.model, env.data
    env.reset("line")
    for zone in env.lines.ids:
        env.lines.set_auto(zone, True)
        env.lines.set_speed(zone, 0.10)
    addresses = m.jnt_qposadr[_robot_indices(m)]
    q0 = d.qpos[addresses].copy()
    count = round(60 / m.opt.timestep)
    stride = max(1, round(0.04 / m.opt.timestep))
    peak = speed = drift = 0.0
    ncon = 0
    start = perf_counter()
    for i in range(0, count, stride):
        env.step(min(count - i, stride))
        peak = max(peak, _penetration(d))
        ncon = max(ncon, d.ncon)
        drift = max(drift, float(np.abs(d.qpos[addresses] - q0).max(initial=0)))
        speed = max(speed, float(np.abs(d.qvel).max()))
    seconds = perf_counter() - start
    final_heights = {
        zone: [float(d.body(f"{zone}_part_{i:02}").xpos[2]) for i in range(5)]
        for zone in env.lines.ids
    }
    on_lines = all(
        np.all(np.abs(np.asarray(z) - d.geom(zone + "_belt").xpos[2]) < 0.10)
        for zone, z in final_heights.items()
    )
    return dict(
        ok=bool(
            not d.warning.number.any()
            and on_lines
            and drift < 0.02
            and peak < 0.005
            and speed < 100
            and abs(d.time - 60.0) < 0.001
        ),
        steps=count,
        dt=m.opt.timestep,
        simulated_s=float(d.time),
        wall_s=seconds,
        real_time_factor=d.time / seconds,
        warnings=d.warning.number.tolist(),
        line_state=env.lines.state(),
        final_heights_m=final_heights,
        all_parts_on_lines=on_lines,
        sample_every_steps=stride,
        peak_abs_velocity_si=speed,
        robot_peak_axis_change=drift,
        max_contacts=ncon,
        max_penetration_m=peak,
    )


def _replay(env):
    """Round-trip through the portable JSON representation, including equipment state."""
    m, d = env.model, env.data
    env.reset("line")
    for zone in env.lines.ids:
        env.lines.set_speed(zone, 0.12)
        env.lines.set_auto(zone, True)
    env.door(True)
    env.step(375)
    frame = json.loads(json.dumps(env.snapshot(), allow_nan=False))
    poses = d.xpos.copy(), d.xquat.copy(), d.cam_xpos.copy(), d.cam_xmat.copy()
    mat, roller = m.geom_matid.copy(), m.geom_quat.copy()
    env.reset("charging")
    env.restore(frame)
    diff = max(
        float(np.abs(a - b).max(initial=0))
        for a, b in zip(poses, (d.xpos, d.xquat, d.cam_xpos, d.cam_xmat), strict=True)
    )
    lights = np.array_equal(mat, m.geom_matid)
    rollers = np.array_equal(roller, m.geom_quat)
    restored = env.snapshot()
    same = all(
        frame[key] == restored[key]
        for key in ("time", "key", "door_open", "lines", "qpos", "qvel", "ctrl", "act")
    )
    return dict(
        ok=bool(diff < 1e-10 and lights and rollers and same),
        max_pose_component_error=diff,
        lights_match=lights,
        rollers_match=rollers,
        state_and_time_match=same,
    )


def _model_stats(model, load_s):
    return dict(
        load_s=load_s,
        bodies=model.nbody,
        joints=model.njnt,
        actuators=model.nu,
        cameras=model.ncam,
        sensors=model.nsensor,
        geoms=model.ngeom,
        colliders=int(np.count_nonzero(model.geom_contype | model.geom_conaffinity)),
        meshes=model.nmesh,
        mesh_triangles=model.nmeshface,
        textures=model.ntex,
        decoded_texture_bytes=model.ntexdata,
    )


def _contract(model, hashes):
    robot = _robot_indices(model)
    joints = {}
    for j in robot:
        joint = model.joint(int(j))
        joints[joint.name] = dict(
            qpos=int(model.jnt_qposadr[j]),
            qvel=int(model.jnt_dofadr[j]),
            unit="m" if model.jnt_type[j] == mj.mjtJoint.mjJNT_SLIDE else "rad",
            limits=model.jnt_range[j].tolist() if model.jnt_limited[j] else None,
        )
    actions = {}
    for i in range(model.nu):
        a = model.actuator(i)
        actions[a.name] = dict(
            index=i,
            limits=model.actuator_ctrlrange[i].tolist() if model.actuator_ctrllimited[i] else None,
        )
    opts = model.opt
    return dict(
        scene=str(SCENE.relative_to(ROOT)),
        sha256=hashes,
        mujoco=mj.__version__,
        frame="SI, Z up, right-handed. Quaternions in wxyz order.",
        scope="Planar TidyBot with static pose presets and independently actuated equipment. "
        "No wheel contact study, mobile manipulation policy or verified grasp.",
        physics=dict(
            timestep_s=opts.timestep,
            gravity_m_s2=opts.gravity.tolist(),
            integrator=mj.mjtIntegrator(opts.integrator).name,
            solver=mj.mjtSolver(opts.solver).name,
            cone=mj.mjtCone(opts.cone).name,
            iterations=opts.iterations,
            tolerance=opts.tolerance,
        ),
        dimensions=dict(nq=model.nq, nv=model.nv, na=model.na, nu=model.nu),
        robot_joints=joints,
        actuators=actions,
        lines={
            zone: dict(
                speed_m_s=[0, 0.30],
                raised_m=0,
                lowered_m=0.062,
                gate=zone + "_gate_drive",
                photoeye=zone + "_photoeye",
                inventory=list(stock),
            )
            for zone, stock in parts.LOADOUT.items()
        },
        presets={
            model.key(i).name: dict(
                robot_qpos=model.key_qpos[i, model.jnt_qposadr[robot]].tolist(),
                ctrl=model.key_ctrl[i].tolist(),
            )
            for i in range(model.nkey)
        },
        cameras={
            model.camera(i).name: dict(
                body=model.body(int(model.cam_bodyid[i])).name,
                vertical_fov_deg=float(model.cam_fovy[i]),
                resolution_px=model.cam_resolution[i].tolist(),
            )
            for i in range(model.ncam)
        },
        sensors=[model.sensor(i).name for i in range(model.nsensor)],
        sites=[model.site(i).name for i in range(model.nsite) if model.site(i).name],
        replay="Factory.snapshot() records a full state. Factory.restore() does not advance time.",
    )


def _task_digest(env):
    """Compare collision geometry and dynamics without relying on decorative geom IDs."""
    m, d = env.model, env.data
    h = hashlib.sha256()
    mask = (m.geom_contype | m.geom_conaffinity) != 0
    for array in (
        d.geom_xpos[mask],
        d.geom_xmat[mask],
        m.geom_size[mask],
        m.geom_type[mask],
        m.geom_contype[mask],
        m.geom_conaffinity[mask],
        m.geom_friction[mask],
        m.geom_solimp[mask],
        m.geom_solref[mask],
        m.cam_intrinsic,
        m.cam_resolution,
        m.cam_fovy,
        d.cam_xpos,
        d.cam_xmat,
        m.key_qpos,
        m.key_ctrl,
        m.jnt_range,
        m.actuator_ctrlrange,
        m.jnt_type,
    ):
        h.update(np.ascontiguousarray(array).tobytes())
    return h.hexdigest()


def _variant(scene, quality, seed):
    from .build import generate

    path = SCENE.with_name("validate_" + uuid4().hex + ".xml")
    meta = path.with_suffix(".json")
    try:
        generate(scene, quality, seed, path)
        xml_hash = hashlib.sha256(path.read_bytes()).hexdigest()
        cfg = json.loads(meta.read_text())["config"]
        t0 = perf_counter()
        env = Factory(path)
        stats = _model_stats(env.model, perf_counter() - t0)
        signature = _task_digest(env)
        access = layout.check(cfg)
        initial = _penetration(env.data)
        for zone in env.lines.ids:
            env.lines.set_speed(zone, 0.08)
        env.step(180)
        depths = _penetration(env.data)
        supported = all(
            abs(
                env.data.body(f"{zone}_part_{i:02}").xpos[2]
                - cfg["stations"][zone][6]
                - parts.describe(kind)["size_m"][2] / 2
            )
            < 0.003
            for zone in env.lines.ids
            for i, kind in enumerate(parts.LOADOUT[zone])
        )
        return dict(
            ok=bool(access["ok"] and initial < 0.0005 and depths < 0.002 and supported),
            scene=scene,
            quality=quality,
            seed=seed,
            xml_sha256=xml_hash,
            task_sha256=signature,
            stats=stats,
            layout_failures=access["failures"],
            initial_depth_m=initial,
            depth_at_180_steps_m=depths,
            all_workpieces_supported=bool(supported),
        ), env.data.qpos.copy()
    finally:
        path.unlink(missing_ok=True)
        meta.unlink(missing_ok=True)


def _variants(seed):
    runs = {}
    samples = {}
    combinations = [(q, "factory_default", q, seed) for q in ("low", "balanced", "high")]
    combinations += [
        (s, s, "balanced", seed)
        for s in ("factory_realistic", "factory_clean", "workcell_minimal", "warehouse")
    ]
    combinations += [
        (label, "factory_randomized", "balanced", s)
        for label, s in (("random", seed), ("repeat", seed), ("other", seed + 1))
    ]
    for label, scene, quality, n in combinations:
        runs[label], samples[label] = _variant(scene, quality, n)
    same_config = runs["random"]["xml_sha256"] == runs["repeat"]["xml_sha256"]
    repeat = np.array_equal(samples["random"], samples["repeat"])
    changed = runs["random"]["xml_sha256"] != runs["other"]["xml_sha256"]
    invariant = all(
        runs[q]["task_sha256"] == runs["balanced"]["task_sha256"] for q in ("low", "high")
    )
    delta = max(float(np.max(np.abs(samples[q] - samples["balanced"]))) for q in ("low", "high"))
    return dict(
        ok=bool(
            same_config
            and repeat
            and changed
            and invariant
            and delta < 1e-8
            and all(row["ok"] for row in runs.values())
        ),
        same_seed_xml_equal=same_config,
        same_seed_state_equal=repeat,
        different_seed_changes_xml=changed,
        quality_task_equal=invariant,
        max_qpos_delta_across_quality=delta,
        runs=runs,
    )


def _viewer_test(env):
    """Measure the native client's sync throughput, distinct from compositor refresh."""
    from .cli import Session, _viewer

    env.reset("line")
    session = Session(env, "robot_hero")
    session.demo(0.0)
    frames, steps = 90, 16
    with _viewer(session) as present:
        for _ in range(10):
            env.step(steps)
            present()
        start = perf_counter()
        for _ in range(frames):
            env.step(steps)
            present()
            if session.done:
                return dict(ok=False, reason="Viewer closed during measurement")
        elapsed = perf_counter() - start
    return dict(
        ok=True,
        camera=session.camera,
        submitted_frames=frames,
        steps_per_frame=steps,
        unpaced_submissions_per_s=frames / elapsed,
        wall_s=elapsed,
        method="Native passive viewer, default window, 10 warm-up frames. "
        "Counts completed sync calls, not displayed compositor frames.",
    )


def validate(skip_variants=False, viewer=False):
    cfg = json.loads((ROOT / "configs" / "factory.json").read_text())
    registry = layout.registry(cfg)
    start = perf_counter()
    env = Factory(SCENE)
    stats = _model_stats(env.model, perf_counter() - start)
    hashes = _dependencies(SCENE)
    viewer_result = _viewer_test(env) if viewer else None
    tests = {
        "layout": layout.check(cfg),
        "docks": _docks(env, registry, cfg["resolution"]),
        "keyframes": _keyframes(env),
        "table": _drop(env, registry, False),
        "bin": _drop(env, registry, True),
        "B01": _line_test(env, "B01"),
        "B02": _line_test(env, "B02"),
        "hold_slow": _powered_hold(env, .10),
        "hold_fast": _powered_hold(env, .20),
        "hold_max": _powered_hold(env, .30),
        "C01": _door_test(env),
        "replay": _replay(env),
        "stability": _burn_in(env),
    }
    if not skip_variants:
        tests["variants"] = _variants(cfg["seed"])
    if viewer:
        tests["viewer"] = viewer_result
    if hashes != _dependencies(SCENE):
        raise RuntimeError("The scene changed during validation. Repeat for the current revision.")
    failed = [name for name, item in tests.items() if not item["ok"]]
    report = dict(
        ok=not failed,
        failed=failed,
        host=_host(),
        stats=stats,
        checks=tests,
        scene_sha256=hashes[str(SCENE.relative_to(ROOT))],
        skipped=[k for k in ("variants", "viewer") if k not in tests],
    )
    _write(CHECKS, report)
    if not failed:
        _write(CONTRACT, _contract(env.model, hashes))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--skip-variants", action="store_true", help="Check only the canonical XML")
    parser.add_argument(
        "--viewer", action="store_true", help="Benchmark the native viewer with mjpython"
    )
    args = parser.parse_args()
    report = validate(**vars(args))
    for key, row in report["checks"].items():
        print(f"{key:14} {'PASS' if row['ok'] else 'FAIL'}")
    print(CHECKS.relative_to(ROOT))
    if not report["ok"]:
        raise SystemExit(1)
    print(CONTRACT.relative_to(ROOT))
