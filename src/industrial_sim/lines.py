"""B01 and B02. All dimensions use station-local +X feed and SI units."""

from math import cos, pi, sin
from xml.etree.ElementTree import SubElement

import mujoco as mj
import numpy as np

from .parts import LOADOUT, build_part


RADIUS = .046
STROKE = .062
FRONT = (pi / 2, 0, 0)
AXLE = (-pi / 2, 0, 0)


def _frame(s, end, edge, h):
    """Slotted extrusion base, cross braces, adjustable feet and return idlers."""
    outer = end - .146
    bottom, top = .079, h - .109
    for sign in (-1, 1):
        y = sign * (edge + .025)
        s.box((0, y, h - .057), (2 * end - .105, .047, .104), "silver",
              f"stringer_{sign}", collide=True)
        s.box((0, y, h + .002), (2 * end - .72, .026, .015), "steel",
              f"guide_{sign}", collide=True)
        for z in (h - .028, h - .067, h - .097):
            s.box((0, y + sign * .024, z), (2 * end - .11, .0014, .006),
                  "steel", detail=2)
            s.box((0, y + sign * .025, z + .0036), (2 * end - .11, .001, .0012),
                  "white", detail=2)
        # Four uprights per side. The channel stays continuous behind each bracket.
        for x in np.linspace(-outer, outer, 4):
            s.box((x, y, (top + bottom)/2), (.059, .059, top - bottom), "silver",
                  collide=True)
            s.box((x, y, bottom + .003), (.063, .063, .011), "dark")
            s.cyl((x, y, .05), .013, .055, "steel", collide=True)
            s.cyl((x, y, .016), .052, .032, "rubber", collide=True)
            s.cyl((x, y, .034), .038, .007, "steel", detail=2)
            for offset in (-.015, .015):
                s.box((x + offset, y + sign * .03, (top + bottom)/2),
                      (.006, .001, top - bottom), "steel", detail=2)
                s.box((x + .03, y + offset, (top + bottom)/2),
                      (.001, .006, top - bottom), "steel", detail=2)
            s.box((x, y + sign * .034, top), (.069, .008, .077), "steel", detail=2)
            for dx in (-.023, .023):
                for dz in (-.024, .024):
                    s.cyl((x + dx, y + sign * .04, top + dz), .005, .005,
                          "silver", euler=FRONT, detail=2)
            if sign == 1:
                s.box((x, 0, .175), (.056, 2 * edge - .009, .054), "silver", collide=True)
                s.box((x + .029, 0, .175), (.002, 2 * edge - .009, .006), "steel", detail=2)
                s.box((x, 0, h - .15), (.054, 2 * edge - .009, .046), "silver", collide=True)
        s.box((0, y, .175), (2 * outer, .048, .054), "silver", collide=True)
        for dz in (-.014, .014):
            s.box((0, y + sign * .025, .175 + dz), (2 * outer, .002, .006), "steel", detail=2)
        for i, (x0, x1) in enumerate(zip(np.linspace(-outer, outer, 4)[:-1],
                                         np.linspace(-outer, outer, 4)[1:])):
            for side in (0, 1):
                a, b = (.187, top - .025) if side else (top - .025, .187)
                offset = y - sign * (.039 + side * .022)
                s.rod((x0, offset, a), (x1, offset, b), .011, "steel", collide=True)
            s.cyl(((x0+x1)/2, y - sign * .027, (a+b)/2), .024, .014, "dark",
                  euler=FRONT, detail=2)
    for x in np.linspace(-end+.25, end-.25, 12):
        s.cyl((x, 0, h - .064), .026, 2 * edge, "steel", euler=FRONT, detail=2)


def _drive(s, end, edge, h):
    """Gearmotor, conduit and machined bearing housings."""
    for index, side in enumerate((-1, 1)):
        x, z = side * (end - RADIUS), h - RADIUS
        # The metal hub rotates separately from the rubber drive surface.
        s.cyl((x, 0, z), RADIUS, 2 * edge + .018, "belt", f"roller_{index}", euler=AXLE)
        s.cyl((x, 0, z), RADIUS, 2 * edge, None, f"drum_{index}", euler=AXLE,
              collide=True, rgba="0 0 0 0", group=3, friction=".86 .003 .0001",
              solref=".006 1", surfacevel="0 0 0 0 0 0")
        for sign in (-1, 1):
            y = sign * edge
            s.cyl((x, y + sign * .023, z), RADIUS, .032, "silver", euler=AXLE)
            s.cyl((x, y + sign * .041, z), .039, .009, "dark", euler=AXLE)
            s.cyl((x, y + sign * .049, z), .012, .016, "steel", euler=AXLE)
            s.box((x, y + sign * .046, z), (.052, .002, .0035), "white",
                  f"roller_{index}_mark_{sign}", detail=2)
            block = x - side * .094
            s.box((block, y + sign * .05, z), (.099, .01, .078), "steel")
            s.box((block, y + sign * .056, z), (.068, .002, .018), "dark", detail=2)
            s.cyl((block, y + sign * .059, z), .01, .006, "silver", euler=FRONT)
            for dx in (-.035, .035):
                for dz in (-.027, .027):
                    s.cyl((block + dx, y + sign * .056, z + dz), .005, .004,
                          "silver", euler=FRONT, detail=2)
    motor_x, motor_z = end - .104, h - .257
    s.box((motor_x, 0, motor_z-.105), (.195, .397, .033), "steel", collide=True)
    s.box((motor_x, -.106, motor_z), (.166, .121, .182), "blue", "gearbox", collide=True)
    s.box((motor_x + .084, -.106, motor_z), (.019, .097, .153), "dark", detail=2)
    for j in range(8):
        s.box((motor_x + .094, -.106, motor_z + (j-3.5)*.018), (.012, .089, .009),
              "blue", detail=2)
    s.cyl((motor_x, .059, motor_z), .081, .209, "blue", "motor", euler=AXLE, collide=True)
    for i in range(18):
        a = 2*pi*i/18
        s.box((motor_x + .083*cos(a), .057, motor_z + .083*sin(a)),
              (.012, .173, .009), "blue", euler=(0, -a, 0), detail=2)
    for y in (-.032, .153):
        s.cyl((motor_x, y, motor_z), .089, .016, "blue", euler=AXLE)
    s.box((motor_x + .053, .165, h - .159), (.077, .041, .266), "dark", collide=True)
    s.box((motor_x + .058, .164, h - .16), (.016, .046, .209), "steel", detail=2)
    for sign in (-1, 1):
        s.box((motor_x - .085, sign * .149, motor_z), (.035, .041, .242), "silver")
    s.box((motor_x, .049, motor_z - .094), (.091, .084, .035), "blue", detail=2)


def _controls(s, end, edge, h):
    """Through-beam photoeye, emergency stop switch and infeed inspection arch."""
    sensor = end - .157
    for sign in (-1, 1):
        y = (edge + .051) * sign
        s.box((sensor, y, h + .006), (.039, .036, .086), "dark",
              f"photocell_{sign}", collide=True)
        s.box((sensor, y, h + .049), (.036, .035, .006), "blue")
        s.cyl((sensor, y - sign * .021, h + .020), .012, .009, "black", euler=FRONT)
        s.cyl((sensor, y - sign * .026, h + .020), .007, .002, "lit_red", euler=FRONT)
        s.cyl((sensor, y + sign * .019, h + .022), .006, .003, "amber",
              f"sense_led_{sign}", euler=FRONT)
        s.cyl((sensor, y, h - .056), .011, .041, "black")
        for i in range(5):
            s.cyl((sensor, y, h - .043 - i * .006), .014, .003, "steel", detail=2)
    # The beam starts just inside the sensor and spans the free belt width.
    SubElement(s.node, "site", name=s.name("beam"), type="sphere", size=".001",
               pos=f"{sensor} {-edge-.018} {h+.02}", zaxis="0 1 0", rgba="0 0 0 0", group="5")
    SubElement(SubElement(s.root, "sensor"), "rangefinder", name=s.name("photoeye"),
               site=s.name("beam"), cutoff=str(2*edge + .034))
    x, y, z = end - .271, -edge - .065, h - .057
    s.box((x, y, z), (.083, .048, .105), "yellow", "control", collide=True)
    for off, r, depth, mat in ((-.025, .025, .011, "black"), (-.042, .016, .031, "red"),
                               (-.053, .024, .021, "red")):
        s.cyl((x, y + off, z), r, depth, mat, euler=FRONT)
    for dx in (-.031, .031):
        for dz in (-.042, .042):
            s.cyl((x+dx, y-.026, z+dz), .0034, .006, "steel", euler=FRONT, detail=2)
    s.cyl((x, y, z + .061), .012, .019, "black")
    s.cyl((x, y, z + .073), .008, .007, "lit_green", "run_led")
    for i in range(12):
        a, b = i*pi/12, (i+1)*pi/12
        mid = .5 * (x + sensor)
        r = .5 * (x - sensor)
        s.rod((mid+r*cos(a), y, z-.071-.102*sin(a)),
              (mid+r*cos(b), y, z-.071-.102*sin(b)), .007, "rubber", detail=2)
    s.cyl((x, y, z-.062), .013, .024, "dark")
    s.cyl((sensor, y, z-.041), .008, .074, "rubber")
    # White enamel equipment tag with a steel rim and rivets.
    x, y, z = end - .554, -edge - .062, h - .114
    s.box((x, y, z), (.307, .016, .161), "steel")
    s.box((x, y-.011, z), (.292, .008, .149), "white")
    s.label(s.id, (x, y-.017, z), .209, .093)
    for dx in (-.131, .131):
        for dz in (-.061, .061):
            s.cyl((x+dx, y-.016, z+dz), .005, .005, "dark", euler=FRONT)
    # A second tag faces the operator at the end of the discharge line.
    if s.id == "B02":
        s.box((end-.010, 0, h-.169), (.012, .266, .135), "steel")
        s.box((end-.002, 0, h-.169), (.005, .255, .124), "white")
        s.label(s.id, (end+.002, 0, h-.169), .178, .081, yaw=pi/2)
        for sign in (-1, 1):
            s.box((end-.019, .112*sign, h-.130), (.026, .018, .075), "dark")
            for offset in (-.048, .048):
                s.cyl((end+.001, .113*sign, h-.169+offset), .004, .004, "dark",
                      euler=(0, pi/2, 0), detail=2)
    arch = -end + .885
    for side in (-1, 1):
        y = side * (edge + .067)
        s.box((arch, y, h + .256), (.042, .042, .635), "silver", collide=True)
        s.box((arch, y + side*.022, h + .256), (.007, .002, .615), "steel", detail=2)
        s.box((arch, y, h + .568), (.043, .043, .015), "black")
        s.box((arch, y, h-.036), (.077, .051, .098), "steel", detail=2)
    s.box((arch, 0, h + .54), (.04, 2*edge + .11, .043), "silver", collide=True)
    s.box((arch, 0, h + .533), (.081, .103, .059), "dark", collide=True)
    s.cyl((arch, 0, h + .49), .025, .039, "black", collide=True)
    s.cyl((arch, 0, h + .472), .02, .003, "blue")
    for dy in (-.109, .109):
        s.box((arch, dy, h + .511), (.038, .088, .017), "dark")
        s.box((arch, dy, h + .501), (.033, .082, .005), "led")


def build(s, length, width, height):
    """Generate one line, three live parts and two staged blanks on a side shelf."""
    end, edge = length / 2, width / 2
    if length < 2.4 or width < .30 or height < .61:
        raise ValueError("Line requires at least 2.4 × 0.30 × 0.61 metres")
    _frame(s, end, edge, height)
    _drive(s, end, edge, height)
    _controls(s, end, edge, height)
    # A separate powered nose section leaves a narrow slot for the retractable blade.
    stop = end - .111
    for name, left, right in (("belt", -end + RADIUS, stop - .006),
                              ("exit", stop + .006, end - RADIUS)):
        # Low-backpressure accumulation belt. Override stock friction on the flat
        # runs only and ramp impedance over 0.2 mm so sliding stock stays supported.
        s.box(((left + right)/2, 0, height - .009), (right - left, width, .018),
              "belt", name, collide=True, surfacevel="0 0 0", priority=1,
              friction=".30 .003 .0001", solref=".02 1", solimp=".01 .99 .0002")
        s.box(((left + right)/2, 0, height - 2*RADIUS + .003),
              (right - left, width, .006), "belt")
    gate = s.body("gate", (stop, 0, height - .006))
    SubElement(gate.node, "inertial", pos="0 0 0", mass=".44",
               diaginertia=".007 .00046 .0066")
    SubElement(gate.node, "joint", name=s.name("gate_slide"), type="slide",
               axis="0 0 -1", range=f"0 {STROKE}", damping="30")
    gate.box((0, 0, 0), (.008, width - .042, .110), "steel", "stop", collide=True,
             priority=1, friction=".12 .001 .0001", solref=".006 1")
    gate.box((0, 0, .048), (.009, width - .04, .015), "amber")
    SubElement(SubElement(s.root, "actuator"), "position", name=s.name("gate_drive"),
               joint=s.name("gate_slide"), kp="7000", kv="245", ctrlrange=f"0 {STROKE}",
               forcerange="-145 145")
    shelf = (-end + .50, edge + .136)
    s.box((*shelf, height - .016), (.54, .20, .032), "steel", "supply", collide=True)
    for dx in (-.2, .2):
        s.rod((shelf[0]+dx, edge+.038, height-.106),
              (shelf[0]+dx, edge+.218, height-.032), .014, "silver")
    for i, x in enumerate((end - .21, .20, -.59)):
        build_part(s, i, x, 0, height)
    for i, dx in enumerate((-.108, .108)):
        build_part(s, i + 3, shelf[0] + dx, shelf[1], height)


class Lines:
    """Drive powered surfaces, blade actuators and finite stock magazines."""

    def __init__(self, model, data):
        self.m, self.d = model, data
        self.ids = tuple(zone for zone in LOADOUT if mj.mj_name2id(
            model, mj.mjtObj.mjOBJ_GEOM, zone + "_belt") >= 0)
        self.drives, self.marks, self.drums = {}, {}, {}
        self.moving = np.flatnonzero(
            (model.body_weldid[model.geom_bodyid] != 0) & (model.geom_contype != 0)
        )
        for zone in self.ids:
            self.drives[zone] = [model.geom(zone + "_" + key).id for key in ("belt", "exit")]
            self.drums[zone] = [model.geom(f"{zone}_drum_{i}").id for i in range(2)]
            names = [f"{zone}_roller_{i}" for i in (0, 1)]
            for name in list(names):
                names += [name + f"_mark_{side}" for side in (-1, 1)]
            self.marks[zone] = [
                model.geom(name).id for name in names
                if mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, name) >= 0
            ]
            # The rim marks start at identity. Disable the compiler's fixed
            # orientation shortcut so subsequent quaternions reach geom_xmat.
            model.geom_sameframe[self.marks[zone]] = mj.mjtSameFrame.mjSAMEFRAME_NONE
        self.reset()

    def reset(self):
        if self.ids:
            self.m.flg_surfacevel = 1
        self.controls = {}
        for zone in self.ids:
            self.controls[zone] = dict(speed=0., phase=0., roller_angle=0., gate=True,
                                       detected=False, auto=False, fed=0)
            self.set_speed(zone, 0.)
            self.set_gate(zone, True)
            self._detect(zone, False)
            self._rotate(zone)

    def set_speed(self, zone, speed):
        if not 0 <= speed <= .30:
            raise ValueError("Expected a speed in [0, 0.30] m/s")
        self.controls[zone]["speed"] = float(speed)
        # surfacevel is expressed in the geom frame, including on the rotated outlet line.
        self.m.geom_surfacevel[self.drives[zone], 0] = speed
        self.m.geom_surfacevel[self.drums[zone], 5] = speed / RADIUS
        self.m.geom(zone + "_run_led").matid[0] = self.m.material(
            "lit_green" if speed else "lit_amber").id

    def set_gate(self, zone, raised):
        self.controls[zone]["gate"] = bool(raised)
        self.d.actuator(zone + "_gate_drive").ctrl[0] = 0. if raised else STROKE

    def set_auto(self, zone, enabled):
        self.controls[zone]["auto"] = bool(enabled)

    def feed(self, zone):
        """Release one spare at an empty infeed. Never touch an active part again."""
        item = self.controls[zone]
        if item["fed"] >= 2:
            return False
        m, d = self.m, self.d
        belt = m.geom(zone + "_belt")
        origin = d.geom(belt.id).xpos
        axes = d.geom(belt.id).xmat.reshape(3, 3)
        point = origin + axes @ np.array([.19 - belt.size[0], 0., belt.size[2]])
        # Conservative local bounds cover both previously fed stock and any
        # robot link entering the infeed. Each collision geom has its own sphere.
        delta = (d.geom_xpos[self.moving] - point) @ axes
        clearance = np.abs(delta - [0, 0, .05]) - [.13, .08, .07]
        if np.any(np.all(clearance < m.geom_rbound[self.moving, None], axis=1)):
            return False
        name = f"{zone}_part_{3 + item['fed']:02}"
        joint = d.joint(name + "_free")
        address = m.joint(name + "_free").qposadr[0]
        initial = m.qpos0[address:address + 7]
        # A disturbed blank is no longer available in the magazine.
        if np.linalg.norm(joint.qpos[:3] - initial[:3]) > .01:
            return False
        joint.qpos[:] = initial
        joint.qpos[:2] = point[:2]
        joint.qvel[:] = 0.
        item["fed"] += 1
        mj.mj_forward(m, d)
        return True

    def before_step(self):
        for zone, item in self.controls.items():
            if item["auto"] and item["speed"] and item["fed"] < 2:
                self.feed(zone)

    def _rotate(self, zone):
        # Rx(-pi/2) puts the cylinder axis along +Y. Marks start along +X.
        angle = self.controls[zone]["roller_angle"] / 2
        c, s = cos(angle), sin(angle)
        indices = self.marks[zone]
        self.m.geom_quat[indices[:2]] = np.array([c, -c, s, s]) * .5**.5
        self.m.geom_quat[indices[2:]] = [c, 0., s, 0.]

    def _detect(self, zone, value):
        self.controls[zone]["detected"] = value
        mat = self.m.material("lit_amber" if value else "amber").id
        for side in (-1, 1):
            self.m.geom(f"{zone}_sense_led_{side}").matid[0] = mat

    def after_step(self):
        for zone, item in self.controls.items():
            detected = bool(self.d.sensor(zone + "_photoeye").data[0] > 0)
            if detected != item["detected"]:
                self._detect(zone, detected)
            if item["speed"]:
                item["phase"] += item["speed"] * self.m.opt.timestep
                item["roller_angle"] = item["phase"] / RADIUS
                self._rotate(zone)

    def state(self):
        return {zone: item.copy() for zone, item in self.controls.items()}

    def restore(self, state):
        if set(state) != set(self.ids):
            raise ValueError("Recorded lines do not match loaded factory")
        for zone, item in state.items():
            self.controls[zone].update(item)
            self.set_speed(zone, item["speed"])
            self.set_gate(zone, item["gate"])
            self._detect(zone, item["detected"])
            self._rotate(zone)
