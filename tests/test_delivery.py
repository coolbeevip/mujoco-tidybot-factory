"""Check the public model, equipment controls, and the renderer interface."""

import hashlib
import json

import numpy as np
import pytest

from industrial_sim import layout
from industrial_sim.bridge import frame
from industrial_sim.build import ROOT, SCENE, configuration
from industrial_sim.cli import Session
from industrial_sim.runtime import Factory


@pytest.fixture
def factory():
    return Factory(SCENE)


def test_scene_and_assets_match_contract():
    contract = json.loads(SCENE.with_name("training_contract.json").read_text())
    for name, expected in contract["sha256"].items():
        assert hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == expected, name


def test_live_and_replay_controls(factory):
    session = Session(factory, "robot_hero")
    for button in "2B+AGD":
        session.handle(button)
    state = factory.lines.state()
    assert state["B01"]["speed"] == 0
    assert state["B02"]["speed"] == pytest.approx(0.125)
    assert state["B02"]["auto"] and not state["B02"]["gate"]
    assert factory.door_open
    session.handle("T")
    assert factory.key == "charging"
    assert not factory.door_open
    assert not factory.lines.state()["B02"]["speed"]
    replay = Session(factory, "wrist", replay=True)
    snap = factory.snapshot()
    for button in "1BAGDTRV":
        replay.handle(button)
    assert replay.camera != "wrist"
    assert factory.snapshot() == snap


def test_recorded_frame_contains_pose_and_light_changes(factory):
    view = frame(factory, 960, 540)
    factory.lines.set_speed("B01", 0.1)
    factory.door(True)
    factory.step(80)
    after = frame(factory, 960, 540)
    assert after["moves"]["B01_run_led"]["material"] == "lit_green"
    assert after["moves"]["C01_lamp_amber"]["material"] == "lit_amber"
    assert after["lines"]["B01"]["phase"] == pytest.approx(0.016)
    assert view["moves"]["B01_roller_1"]["quat"] != after["moves"]["B01_roller_1"]["quat"]
    assert all(c["time_s"] == factory.data.time for c in after["cameras"])
    for cam in after["cameras"]:
        r = np.array(cam["rotation_RDF_to_world"])
        np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-8)
        assert np.linalg.det(r) == pytest.approx(1.0)


def test_randomized_stock_uses_station_frame():
    cfg = configuration("factory_randomized", "balanced", 42)
    stations = layout.registry(cfg)
    for zone, axis, index in [("B01", 1, 0), ("B02", 0, 2)]:
        entry = stations[zone]
        for number in [1, 2]:
            part = entry["parts"][f"{zone}_part_{number:02}"]
            assert part["world_position_m"][axis] - entry["world_position_m"][axis] == pytest.approx(
                cfg["lateral_m"][index + number - 1], abs=1.0e-8
            )


def test_recording_uses_actual_build_seed(tmp_path):
    from types import SimpleNamespace
    from industrial_sim import cli

    output = tmp_path / "recording.jsonl"
    args = SimpleNamespace(
        xml=SCENE, scene="other", quality="low", seed=789, camera="free", key="line",
        replay=None, record=output, headless=True, demo=False, duration=.032,
    )
    cli.run(args)
    frames = [json.loads(line) for line in output.read_text().splitlines()]
    assert all(f["config"] == dict(scene="factory_default", quality="balanced", seed=42)
               for f in frames)


def test_unverified_build_metadata(tmp_path):
    from industrial_sim.cli import recorded_config

    xml = tmp_path / "custom.xml"
    meta = xml.with_suffix(".json")
    meta.write_text(json.dumps({"config": {"seed": 999}}))
    assert recorded_config(xml, "current")["seed"] is None
    meta.write_text(json.dumps({"xml_sha256": "older"}))
    with pytest.raises(ValueError, match="does not match"):
        recorded_config(xml, "current")
