"""Station-level mechanical checks independent of the robot and display server."""

import json
from pathlib import Path
import unittest
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from industrial_sim import layout, stations
from industrial_sim.builder import Builder


def machine(zone, build, quality="balanced", probe=False):
    root = ET.fromstring('<mujoco><compiler angle="radian"/><asset/><worldbody/></mujoco>')
    build(Builder(root, zone, quality=quality))
    for material in sorted({g.get("material") for g in root.iter("geom")}):
        ET.SubElement(root.find("asset"), "material", name=material)
    if probe:
        body = ET.SubElement(root.find("worldbody"), "body", name="gauge", pos="0 -2 1")
        ET.SubElement(body, "freejoint", name="gauge_q")
        ET.SubElement(body, "geom", name="sphere", type="sphere", size="0.022")
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    return model, data


class MachineTest(unittest.TestCase):
    def test_drive_limits_and_return(self):
        for quality in ("low", "balanced", "high"):
            with self.subTest(quality=quality):
                model, data = machine("C01", stations.cnc, quality)
                limits = model.joint("C01_door_slide").range
                np.testing.assert_allclose(limits, [0, 0.96])
                np.testing.assert_allclose(model.actuator("C01_door_drive").ctrlrange, limits)
                for target in (0.96, 0):
                    data.actuator("C01_door_drive").ctrl[0] = target
                    for _ in range(20):
                        mj.mj_step(model, data, nstep=50)
                        self.assertEqual(data.ncon, 0)
                        self.assertTrue(-1e-5 <= data.qpos[0] <= 0.96001)
                    self.assertAlmostEqual(data.qpos[0], target, places=5)
                    self.assertAlmostEqual(data.body("C01_door").xpos[0], 0.12-target, places=5)

    def test_aperture_and_guard(self):
        model, data = machine("C01", stations.cnc, probe=True)

        def hits(x, y, z):
            # Static clearance samples only. The servo is exercised separately.
            data.joint("gauge_q").qpos[:3] = (x, y, z)
            mj.mj_forward(model, data)
            return {model.geom(i).name for c in data.contact for i in c.geom}

        self.assertIn("C01_guard", hits(-1.91, -0.56, 1))
        for x in (-0.28, 0.12, 0.52):
            self.assertIn("C01_door_panel", hits(x, -0.94, 1.02))
        data.joint("C01_door_slide").qpos[0] = 0.96
        for x in (-0.28, 0.12, 0.52):
            for y in np.linspace(-1.2, -0.695, 12):
                self.assertFalse(hits(x, y, 1.02))
        self.assertIn("C01_fixture", hits(0.12, -0.695, 0.857))

    def test_lens_has_clear_view_and_trays_are_open(self):
        for quality in ("low", "high"):
            model, data = machine("D01", stations.inspection, quality, probe=True)
            hit = np.zeros(1, dtype=np.int32)
            depth = mj.mj_ray(model, data, np.array([0, -0.145, 1.42]),
                              np.array([0., 0., -1.]), None, True, -1, hit)
            self.assertAlmostEqual(depth, 0.62)
            self.assertEqual(model.geom(hit[0]).name, "D01_fixture")
            for x, tray in ((-0.571, "ok"), (0.571, "ng")):
                mj.mj_resetData(model, data)
                data.joint("gauge_q").qpos[:3] = (x, -0.165, 0.96)
                mj.mj_step(model, data, nstep=500)
                self.assertAlmostEqual(data.body("gauge").xpos[2], 0.792+0.022, delta=0.002)
                self.assertIn(f"D01_{tray}", {model.geom(i).name for c in data.contact for i in c.geom})


class LayoutTest(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[1] / "configs" / "factory.json"
        self.cfg = json.loads(path.read_text())

    def test_route_and_robot_docks(self):
        result = layout.check(self.cfg)
        self.assertTrue(result["ok"], result["failures"])
        self.assertEqual(result["docks"].keys(), self.cfg["stations"].keys())
        for key, pose in {"B01": [-0.9, -1, np.pi], "C02": [3.5, 2.82, np.pi/2],
                          "F01": [-5.6, -5.91, -np.pi/2]}.items():
            np.testing.assert_allclose(result["docks"][key]["dock"], pose)
        self.assertGreaterEqual(result["aisle_clear_m"], self.cfg["aisle"])

    def test_detects_blocked_approach(self):
        self.cfg["stations"]["A03"][1:3] = [-0.8, -1]
        result = layout.check(self.cfg)
        self.assertFalse(result["ok"])
        self.assertIn("A03", result["docks"]["B01"]["blocked_by"])

    def test_registry_tracks_rotated_and_filtered_stations(self):
        self.cfg["stations"] = {"B02": self.cfg["stations"]["B02"]}
        records = json.loads(json.dumps(layout.registry(self.cfg)))
        self.assertEqual(list(records), ["B02"])
        work = records["B02"]["parts"]
        self.assertEqual(len(work), 5)
        self.assertEqual(work["B02_part_00"]["world_position_m"][:2], [3.5, -1.29])


if __name__ == "__main__":
    unittest.main()
