"""Offline physical checks of the complete two-line assembly, isolated from the hall."""

import json
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import numpy as np
import pytest

from industrial_sim import cli, lines, parts
from industrial_sim.builder import elem, station
from industrial_sim.runtime import Factory
from industrial_sim.validation import _powered_hold


def line_xml(path, quality="balanced"):
    root = ET.Element("mujoco")
    elem(root, "compiler", angle="radian")
    elem(root, "option", timestep=.002, integrator="implicitfast", cone="elliptic")
    assets = elem(root, "asset")
    world = elem(root, "worldbody")
    elem(world, "geom", type="plane", size="8 8 .1", name="floor")
    lines.build(station(root, "B01", quality=quality), 3.5, .50, .75)
    lines.build(station(root, "B02", (4, 1, 0), -np.pi/2, quality), 3., .45, .75)
    names = {g.get("material") for g in world.iter("geom")} - {None}
    for name in sorted(names | {"lit_amber", "lit_green"}):
        elem(assets, "material", name=name)
    elem(elem(root, "keyframe"), "key", name="line")
    ET.ElementTree(root).write(path, encoding="unicode")
    return path


@pytest.fixture
def cell(tmp_path):
    return Factory(line_xml(tmp_path / "fixture.xml"))


def test_catalog_and_idle_support(cell):
    assert cell.data.ncon == 0
    assert set(parts.CATALOG) == set(parts.LOADOUT["B01"] + parts.LOADOUT["B02"])
    initial = cell.data.qpos.copy()
    cell.step(250)
    for zone, kinds in parts.LOADOUT.items():
        for index, kind in enumerate(kinds):
            name = f"{zone}_part_{index:02}"
            body = cell.model.body(name)
            spec = parts.describe(kind)
            assert body.mass[0] == pytest.approx(spec["mass_kg"])
            assert np.all(body.inertia > 0)
            address = cell.model.joint(name + "_free").qposadr[0]
            np.testing.assert_allclose(cell.data.body(name).xpos, initial[address:address+3],
                                       atol=.0004, rtol=0)


def test_gates_and_detectors_on_rotated_lines(cell):
    for zone in cell.lines.ids:
        cell.lines.set_speed(zone, .10)
    cell.step(500)
    d = cell.data
    for zone, state in cell.lines.state().items():
        assert state["detected"]
        assert state["phase"] == pytest.approx(.10)
        assert state["roller_angle"] == pytest.approx(.10 / lines.RADIUS)
        assert d.joint(zone + "_gate_slide").qpos[0] < .002
    assert 1.585 < d.body("B01_part_00").xpos[0] < 1.595
    assert -.352 < d.body("B02_part_00").xpos[1] < -.342
    # The first mark lies along +X when stopped and rotates with the driven drum.
    assert d.geom("B01_roller_0_mark_1").xmat[0] == pytest.approx(np.cos(.1/lines.RADIUS))
    for zone in cell.lines.ids:
        cell.lines.set_gate(zone, False)
    cell.step(425)
    for zone, state in cell.lines.state().items():
        assert not state["detected"]
        assert d.joint(zone + "_gate_slide").qpos[0] > .060
    assert d.body("B01_part_00").xpos[0] > 1.64
    assert d.body("B02_part_00").xpos[1] < -.40


@pytest.mark.parametrize("speed", [.10, .20, .30])
def test_powered_hold_at_two_timesteps(cell, speed):
    cell.model.opt.impratio = 10
    for dt in (.002, .001):
        cell.model.opt.timestep = dt
        result = _powered_hold(cell, speed)
        assert result["ok"], result


def test_stop_slip_and_magazine_interlock(cell):
    with pytest.raises(ValueError):
        cell.lines.set_speed("B01", .31)
    cell.lines.set_auto("B01", True)
    cell.lines.set_speed("B01", .2)
    cell.step(100)
    blank = cell.data.joint("B01_part_03_free")
    assert .18 < blank.qvel[0] < .21
    assert abs(cell.data.joint("B02_part_01_free").qvel[1]) < 1e-4
    assert not cell.lines.feed("B01")
    assert cell.lines.state()["B01"]["fed"] == 1
    x = blank.qpos[0]
    cell.lines.set_speed("B01", 0.)
    assert blank.qvel[0] > .18
    cell.step(100)
    assert .0001 < blank.qpos[0] - x < .025
    assert abs(blank.qvel[0]) < .002
    cell.lines.set_speed("B01", .2)
    cell.step(500)
    assert cell.lines.state()["B01"]["fed"] == 2
    assert not cell.lines.feed("B01")


def test_release_fall_and_no_remote_drive(cell):
    cell.lines.set_gate("B01", False)
    cell.lines.set_speed("B01", .1)
    part = cell.data.joint("B01_part_00_free")
    cell.step(1350)
    assert part.qpos[0] > 1.8 and part.qpos[2] < .075
    x = part.qpos[0]
    cell.lines.set_speed("B01", .28)
    cell.step(250)
    assert abs(part.qpos[0] - x) < .001


def test_snapshot_reset_and_quality(cell, tmp_path):
    low = Factory(line_xml(tmp_path / "low.xml", "low"))
    nominal = cell.data.qpos.copy()
    for env in (cell, low):
        env.lines.set_speed("B02", .15)
        env.lines.set_auto("B02", True)
        env.step(300)
    np.testing.assert_allclose(cell.data.qpos, low.data.qpos, atol=1e-8, rtol=0)
    before = json.loads(json.dumps(cell.snapshot()))
    poses = cell.data.xpos.copy()
    cell.step(40)
    expected = cell.data.qpos.copy()
    cell.reset()
    np.testing.assert_array_equal(cell.data.qpos, nominal)
    cell.restore(before)
    np.testing.assert_allclose(cell.data.xpos, poses, atol=1e-12)
    assert cell.lines.state() == before["lines"]
    cell.step(40)
    np.testing.assert_allclose(cell.data.qpos, expected, atol=1e-10, rtol=0)


def test_headless_cli_replay_never_integrates(cell, tmp_path, monkeypatch, capsys):
    log = tmp_path / "line.jsonl"
    args = SimpleNamespace(
        xml=cell.xml_path, camera="free", key="line", scene="fixture",
        quality="balanced", seed=42, replay=None, record=log, headless=True,
        demo=True, duration=.82,
    )
    cli.run(args)
    report = capsys.readouterr().out
    frames = [json.loads(line) for line in log.read_text().splitlines()]
    assert frames[0]["config"] == dict(scene=None, quality=None, seed=None)
    assert frames[0]["time"] == 0.
    assert frames[-1]["time"] == pytest.approx(.82)
    assert frames[-1]["lines"]["B01"]["detected"]
    args.replay, args.record = log, None
    monkeypatch.setattr(Factory, "step", lambda *_: pytest.fail("Replay attempted a physics step"))
    cli.run(args)
    assert capsys.readouterr().out == report
