"""Regenerate the standard model or a named sibling variant."""

import argparse
from industrial_sim.build import generate, SCENE, VARIANTS, QUALITIES

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--config", choices=VARIANTS, default=VARIANTS[0])
parser.add_argument("--quality", choices=QUALITIES, default="balanced")
parser.add_argument("--seed", type=int, default=42)
args = parser.parse_args()
name = "scene" if args.config == "factory_default" else args.config
print(generate(args.config, args.quality, args.seed, SCENE.with_name(name + ".xml")))
