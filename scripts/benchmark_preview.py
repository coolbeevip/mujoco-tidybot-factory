"""Measure native render/readback throughput including belt simulation."""

import json
from time import perf_counter

import mujoco as mj

from industrial_sim.build import ROOT, SCENE, QUALITIES, generate
from industrial_sim.cameras import options
from industrial_sim.runtime import Factory

report = dict(
    resolution=[960, 540],
    camera="robot_hero",
    warmup=10,
    frames=90,
    steps_per_frame=16,
    method="Unpaced offscreen RGB readback including stepping. No disk IO or display vsync.",
    results={},
)
for quality in QUALITIES:
    path = SCENE.with_name("benchmark_" + quality + ".xml")
    generate(quality=quality, output_path=path)
    env = Factory(path)
    env.lines.set_speed("B01", 0.10)
    option = options(report["camera"])
    with mj.Renderer(env.model, 540, 960, max_geom=env.model.ngeom + 200) as renderer:
        for i in range(report["frames"] + report["warmup"]):
            if i == report["warmup"]:
                start = perf_counter()
            env.step(report["steps_per_frame"])
            renderer.update_scene(env.data, camera=report["camera"], scene_option=option)
            renderer.render()
        duration = perf_counter() - start
    report["results"][quality] = dict(elapsed_s=duration, fps=report["frames"] / duration)
    print(quality, report["results"][quality])
out = ROOT / "outputs/checks/performance.json"
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(json.dumps(report, indent=2) + "\n")
