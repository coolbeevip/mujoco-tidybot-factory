import hashlib
import argparse
import json
from pathlib import Path
from industrial_sim.build import ROOT, SCENE
from industrial_sim.cameras import capture, PAIRS
from industrial_sim.runtime import Factory

p = argparse.ArgumentParser(description="Capture same-time MuJoCo observations.")
p.add_argument("--xml", type=Path, default=SCENE)
p.add_argument("--out", type=Path, default=ROOT / "outputs/native")
p.add_argument("--key", default="line")
p.add_argument("--replay", type=Path)
p.add_argument("--frame", type=int, default=-1)
p.add_argument("--resolution")
p.add_argument("--views", nargs="+")
p.add_argument("--pairs", action="store_true")
p.add_argument("--rgb-only", action="store_true")
a = p.parse_args()
env = Factory(a.xml, a.key)
if a.replay:
    snap = json.loads(a.replay.read_text().splitlines()[a.frame])
    digest = hashlib.sha256(a.xml.read_bytes()).hexdigest()
    if snap.get("xml_sha256", digest) != digest:
        raise ValueError("Replay needs the XML used for recording.")
    env.restore(snap.get("state", snap))
size = (
    list(map(int, a.resolution.split("x")))
    if a.resolution
    else json.loads(a.xml.with_suffix(".json").read_text())["config"]["resolution"]
)
capture(env, a.out, *size, PAIRS if a.pairs else a.views, not a.rgb_only)
