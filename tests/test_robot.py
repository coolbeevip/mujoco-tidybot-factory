"""Offline checks for the Menagerie adapter, calibration and static factory presets."""

from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest

from industrial_sim import robot


@pytest.fixture(scope="module")
def model():
    root = robot.robot_xml()
    assert root.find("keyframe") is None
    for mesh in root.findall("asset/mesh"):
        path = robot.ROOT / "scenes/mujoco" / mesh.get("file")
        mesh.set("file", str(path.resolve(strict=True)))
    # Put a free part and unrelated servo before the robot to catch fixed offsets.
    part = ET.fromstring('<body pos="5 -2 1"><freejoint name="part"/>'
                         '<geom type="box" size=".03 .04 .06"/></body>')
    gate = ET.fromstring('<body pos="5 0 1"><joint name="gate" type="slide"/>'
                         '<geom type="box" size=".05 .04 .06"/></body>')
    root.find("worldbody").insert(0, gate)
    root.find("worldbody").insert(0, part)
    root.find("actuator").insert(0, ET.fromstring('<position joint="gate" name="gate" kp="1"/>'))
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def test_original_calibration_and_ranges(model):
    upstream = mj.MjModel.from_xml_path(str(robot.UPSTREAM))
    assert [upstream.key(i).name for i in range(upstream.nkey)] == ["home", "retract"]
    assert (upstream.njnt, upstream.nu, upstream.nmesh) == (18, 11, 20)
    for i in range(upstream.njnt):
        joint = upstream.joint(i)
        for attr in ("type", "axis", "limited", "range"):
            np.testing.assert_array_equal(getattr(joint, attr), getattr(model.joint(joint.name), attr))
    for i in range(upstream.nu):
        servo = upstream.actuator(i)
        for attr in ("ctrlrange", "forcerange", "gainprm", "biasprm"):
            np.testing.assert_array_equal(getattr(servo, attr), getattr(model.actuator(servo.name), attr))
    for name in ("base", "wrist"):
        np.testing.assert_array_equal(upstream.cam_resolution[upstream.camera(name).id],
                                      model.cam_resolution[model.camera(name).id])
        for attr in ("pos", "quat", "fovy"):
            np.testing.assert_array_equal(getattr(upstream.camera(name), attr),
                                          getattr(model.camera(name), attr))
        assert model.body(model.camera(name).bodyid[0]).name == (
            "base_link" if name == "base" else "bracelet_link")
    np.testing.assert_array_equal(model.site("pinch_site").pos, upstream.site("pinch_site").pos)


@pytest.mark.parametrize("name", robot.PRESETS)
def test_static_preset(model, name):
    qpos, ctrl = robot.pose(model, name)
    assert qpos.shape == (model.nq,) and ctrl.shape == (model.nu,)
    np.testing.assert_array_equal(qpos[:8], [5, -2, 1, 1, 0, 0, 0, 0])
    assert ctrl[0] == 0
    d = mj.MjData(model)
    d.qpos[:] = qpos
    d.ctrl[:] = ctrl
    mj.mj_forward(model, d)
    assert d.ncon == 0
    targets = {"line": (-1.46, -1, .83), "bench": (3.5, 3.52, .90),
               "extended": (-1.46, -1, .9502)}
    if name in targets:
        np.testing.assert_allclose(robot.pad_tip(d), targets[name], atol=1e-7)
    mj.mj_step(model, d, nstep=round(1 / model.opt.timestep))
    mj.mj_forward(model, d)
    assert d.ncon == 0 and not d.warning.number.any()
    assert np.max(np.abs(d.qpos[8:] - qpos[8:])) < .005
    if name in targets:
        np.testing.assert_allclose(robot.pad_tip(d), targets[name], atol=.0005)


def test_reject_unreachable_targets(model):
    with pytest.raises(ValueError, match="Unreachable"):
        robot.pose(model, "bench", {"C02": {"dock": (0, 0, 0), "operation_world_m": [8, 0, 1]}})
    with pytest.raises(ValueError, match="Unknown"):
        robot.pose(model, "missing")
