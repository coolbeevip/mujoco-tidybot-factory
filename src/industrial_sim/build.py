"""Generate an offline MJCF and its resolved, backend-independent station registry."""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

from . import hall, stations, lines, layout, finishes, robot
from .builder import Builder, elem, fmt

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "scenes/mujoco/scene.xml"
VARIANTS = ("factory_default", "factory_clean", "factory_realistic",
            "factory_randomized", "workcell_minimal", "warehouse")
QUALITIES = ("low", "balanced", "high")


def configuration(scene, quality, seed):
    if scene not in VARIANTS or quality not in QUALITIES:
        raise ValueError((scene, quality))
    cfg = json.loads((ROOT / "configs/factory.json").read_text())
    cfg.update(scene=scene, quality=quality, seed=seed,
               palette=json.loads((ROOT / "configs/materials.json").read_text()))
    zones = cfg["stations"]
    if scene == "factory_clean":
        cfg["stations"] = {k:v for k,v in zones.items() if v[0] not in ("cart","mill")}
    if scene == "workcell_minimal":
        cfg["stations"] = {k:zones[k] for k in ("B01","C02")}
    if scene == "warehouse":
        cfg["stations"] = {k:v for k,v in zones.items() if v[0] in ("rack","cart","reject","charger")}
    if scene == "factory_realistic":
        cfg["lights"]["window_watts"] *= 1.28
    if scene == "factory_randomized":
        rng = np.random.default_rng(seed)
        for key in ("A03", "E03"):
            zones[key][1] += rng.uniform(-.09,.09)
            zones[key][2] += rng.uniform(-.09,.09)
        cfg["lights"]["ceiling_watts"] *= rng.uniform(.83,1.12)
        cfg["palette"]["blue"][0] = rng.choice(["2362bc","247985","1b468f"])
        cfg["lateral_m"] = rng.uniform(-.034,.034,4).tolist()
    return cfg


def camera(node, name, eye, target, fovy):
    forward = np.subtract(target, eye, dtype=float)
    forward /= np.linalg.norm(forward)
    right = np.cross(forward,[0,0,1]) if np.any(forward[:2]) else np.array([1.,0,0])
    right /= np.linalg.norm(right)
    elem(node, "camera", name=name, pos=eye, xyaxes=[*right,*np.cross(right,forward)], fovy=fovy)


def environment(root,cfg):
    world = root.find("worldbody")
    quality = cfg["quality"]
    root.find("option").set("timestep",fmt(cfg["timestep"]))
    elem(root, "statistic", center=[0,0,1], extent=12)
    visual = elem(root,"visual")
    elem(visual,"global",offwidth=1920,offheight=1080, azimuth=111, elevation=-29)
    elem(visual,"quality",shadowsize=dict(low=512,balanced=2048,high=4096)[quality],
         offsamples=dict(low=0,balanced=2,high=4)[quality])
    near,far = cfg["clip"]
    elem(visual,"map",znear=near/12,zfar=far/12,shadowscale=1.1)
    elem(visual,"headlight",ambient=[.38,.385,.395],diffuse=[.2]*3,specular=[.04]*3)
    elem(world,"light",name="sky",type="spot",pos=[-3.8,-3.3,4.23],dir=[.5,.36,-1],cutoff=59,exponent=.5,attenuation=[1,0,0],
         diffuse=[.36,.355,.34],specular=[.28]*3,castshadow=quality!="low")
    elem(world,"light",name="ceiling",type="directional",pos=[3,1,5],dir=[-.7,-.5,-1],
         diffuse=np.array([.37,.39,.42])*cfg["lights"]["ceiling_watts"]/152,
         specular=[.19]*3,castshadow=False)
    for name,(eye,target,angle) in cfg["shots"].items():
        if name == "robot_follow":
            node = world.find(".//body[@name='base_link']")
            def local(p):
                return [-.9-p[0],-1-p[1],p[2]]
            camera(node,name,local(eye),local(target),angle)
        else:
            camera(world,name,eye,target,angle)


def assemble(cfg,registry):
    root = robot.robot_xml()
    root.set("model","Precision parts factory")
    quality = cfg["quality"]
    finishes.install(root,cfg)
    environment(root,cfg)
    if cfg["scene"] == "workcell_minimal":
        s = Builder(root,"R01",quality=quality)
        s.box((0,0,-.08),(*cfg["size"][:2],.16),"concrete","floor",collide=True,
              friction=[.84,.004,.0001])
    else:
        hall.hall(root,cfg,quality)
    badge = Builder(root,"mark",node=root.find(".//body[@name='base_link']"))
    badge.label("TidyBot",(.052,.2308,.246),.116,.026,yaw=math.pi)
    labels = dict(badge.shared["labels"])
    for key,(kind,x,y,deg,w,d,h) in cfg["stations"].items():
        s = Builder(root,key,[x,y,0],math.radians(deg),quality)
        if kind == "line":
            lines.build(s,w,d,h)
            s.box((w/2-.114,0,.169),(.009,.176,.063),"steel")
            s.label(key,(w/2-.108,0,.169),.133,.046,yaw=math.pi/2)
            elem(s.node,"camera",name=key+"_camera",pos=[-w/2+.885,0,h+.468],fovy=61)
        elif kind == "rack":
            hall.rack(s,cfg["seed"])
        elif kind in ("cart","reject"):
            getattr(hall,kind)(s)
        elif kind == "mill":
            stations.cnc(s,simple=True)
        else:
            getattr(stations,kind)(s)
            if kind == "inspection":
                elem(s.node,"camera",name=key+"_camera",pos=[0,-.145,1.42],fovy=45)
        labels.update(s.shared["labels"])
        px,py,yaw = registry[key]["dock"]
        hall.dock(Builder(root,"bay"+key,quality=quality),[px,py],yaw)
    if "lateral_m" in cfg:
        for offset,body in zip(cfg["lateral_m"],[b for b in root.find("worldbody").findall("body")
                                                 if b.find("freejoint") is not None and
                                                 b.get("name").endswith(("1","2"))]):
            pos = np.fromstring(body.get("pos"),sep=" ")
            pos[int(body.get("name").startswith("B01"))] += offset
            body.set("pos",fmt(pos))
    for cam in root.find("worldbody").iter("camera"):
        if cam.get("name") not in ("base","wrist"):
            cam.set("resolution",fmt(cfg["resolution"]))
    finishes.nameplates(root,labels)
    return root, labels


def generate(scene="factory_default",quality="balanced",seed=42,output_path=SCENE):
    path = Path(output_path).resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    cfg = configuration(scene,quality,seed)
    check = layout.check(cfg)
    if not check["ok"]:
        raise ValueError(check["failures"])
    registry = layout.registry(cfg)
    root, labels = assemble(cfg,registry)
    ET.indent(root)
    tree = ET.ElementTree(root)
    tree.write(path,encoding="unicode")
    model = mj.MjModel.from_xml_path(str(path))
    keys = elem(root,"keyframe")
    for name in ("line","charging","aisle","bench","extended","stowed"):
        qpos,ctrl = robot.pose(model,name,registry)
        elem(keys,"key",name=name,qpos=qpos,ctrl=ctrl)
    ET.indent(root)
    tree.write(path,encoding="unicode")
    mj.MjModel.from_xml_path(str(path))
    path.with_suffix(".json").write_text(json.dumps(dict(config=cfg,labels=labels),indent=2)+"\n")
    if path == SCENE:
        defs = ROOT/"scenes/definitions"
        defs.mkdir(parents=True,exist_ok=True)
        for name, obj in (("stations",registry),("access",check)):
            (defs/(name+".json")).write_text(json.dumps(obj,indent=2)+"\n")
    return path
