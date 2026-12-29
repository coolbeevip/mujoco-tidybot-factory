"""Synchronous factory physics and state replay. There is no robot controller."""

from pathlib import Path

import mujoco as mj
import numpy as np

from .lines import Lines


class Factory:
    """Each instance owns its compiled model, data and equipment commands."""

    def __init__(self, xml_path, key="line"):
        self.xml_path = Path(xml_path).resolve()
        self.model = mj.MjModel.from_xml_path(str(self.xml_path))
        self.data = mj.MjData(self.model)
        self.lines = Lines(self.model, self.data)
        self.has_door = mj.mj_name2id(
            self.model, mj.mjtObj.mjOBJ_ACTUATOR, "C01_door_drive"
        ) >= 0
        self.lamps = {}
        for name in ("C01_lamp_red", "C01_lamp_amber", "C01_lamp_green", "F01_lamp_green"):
            index = mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_GEOM, name)
            if index >= 0:
                self.lamps[name] = index
        self.reset(key)

    def reset(self, key=None):
        m, d = self.model, self.data
        key = self.key if key is None else key
        mj.mj_resetDataKeyframe(m, d, m.key(key).id)
        self.key = key
        self.lines.reset()
        self.door_open = False
        self._lights()
        mj.mj_forward(m, d)

    def door(self, opened):
        """Command the physical CNC slide. A missing CNC is a valid scene variant."""
        if not self.has_door:
            raise ValueError("This scene has no CNC door drive")
        self.door_open = bool(opened)
        self.data.actuator("C01_door_drive").ctrl[0] = .96 if opened else 0.

    def _lights(self):
        color = "green"
        if self.has_door:
            slide = float(self.data.joint("C01_door_slide").qpos[0])
            if abs(slide - (.96 if self.door_open else 0.)) > .005:
                color = "amber"
            elif self.door_open:
                color = "red"
        for lamp, index in self.lamps.items():
            hue = lamp.split("_")[-1]
            on = self.key == "charging" if lamp.startswith("F01_") else hue == color
            self.model.geom_matid[index] = self.model.material(("lit_" if on else "") + hue).id

    def step(self, n=1):
        """Advance exactly n model timesteps, then refresh poses at the final time."""
        if not isinstance(n, (int, np.integer)) or n < 1:
            raise ValueError("Expected a positive integer physics step count")
        m, d = self.model, self.data
        for _ in range(n):
            self.lines.before_step()
            mj.mj_step(m, d)
            self.lines.after_step()
            if np.any(d.warning.number):
                raise FloatingPointError(f"MuJoCo warning at {d.time:.4f} s: {d.warning.number}")
        if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            raise FloatingPointError(f"Invalid simulation state at {d.time:.4f} s")
        self._lights()
        mj.mj_forward(m, d)

    def snapshot(self):
        """Materialize a portable state. Cameras and rigid poses derive from qpos."""
        d = self.data
        return dict(time=float(d.time), key=self.key, qpos=d.qpos.tolist(),
                    qvel=d.qvel.tolist(), ctrl=d.ctrl.tolist(), act=d.act.tolist(),
                    warmstart=d.qacc_warmstart.tolist(), door_open=self.door_open,
                    lines=self.lines.state())

    def restore(self, snapshot):
        """Recompute geometry and sensors without integrating physics."""
        d = self.data
        self.key = snapshot["key"]
        d.time = snapshot["time"]
        for name in ("qpos", "qvel", "ctrl", "act"):
            target = getattr(d, name)
            value = np.asarray(snapshot[name], dtype=np.float64)
            if value.shape != target.shape or not np.isfinite(value).all():
                raise ValueError(f"Invalid or mismatched recorded array {name}")
            target[:] = value
        self.door_open = snapshot["door_open"]
        self.lines.restore(snapshot["lines"])
        self._lights()
        d.qacc_warmstart[:] = snapshot["warmstart"]
        mj.mj_forward(self.model, d)
