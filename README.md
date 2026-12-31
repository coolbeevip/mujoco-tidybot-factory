# TidyBot at the precision parts conveyor

[Watch the 32-second tour](https://raw.githubusercontent.com/coolbeevip/mujoco-tidybot-factory/main/outputs/factory.mp4) · [Quick start](docs/quickstart.md) · [Floor plan](docs/layout.png) · [Validation](docs/validation.md)

![Stanford TidyBot inspecting a machined flange at the B01 stop, rendered in Blender](outputs/blender/robot_hero.png)

Run two independently powered conveyors, open a CNC door and see the parts through Stanford TidyBot’s base and wrist cameras. MuJoCo computes the contacts. Blender can render the same instant from a saved state. The robot uses six static inspection poses. The demonstration has no autonomous picking or navigation.

## Open the factory

Install [uv](https://docs.astral.sh/uv/) and [Python 3.12](https://www.python.org/downloads/). The repository includes the [official TidyBot MJCF](assets/ASSETS.md), meshes, materials, compiled-scene inputs and [packed Blender project](scenes/blender/factory.blend). The first dependency installation may need a network connection.

```bash
git clone https://github.com/coolbeevip/mujoco-tidybot-factory.git
cd mujoco-tidybot-factory
uv sync --frozen
uv run python scripts/setup_assets.py
uv run mjpython -m industrial_sim.cli --scene factory_default
```

Use `mjpython` for the macOS viewer. On Linux use `python` with a working graphics context. For a six-second equipment demonstration, append `--demo --duration 6`.

| In the viewer | Action |
| --- | --- |
| `1` / `2`, then `B` | Select B01 or B02 and start or stop that belt |
| `+` / `-`, `G` | Change speed or toggle the physical gate |
| `F` / `A` | Release a blank or toggle automatic feeding. Each line has two spares |
| `D` | Slide the CNC door open or closed |
| `J` / `K` | Previous or next camera |
| `T` / `R` | Change robot preset or reset the current one. Both reset the equipment |
| `P` / `I` / `Q` | Pause, print status or exit |

## See the same instant twice

When recording with `--xml`, the CLI reads the scene, quality and seed from the adjacent JSON only when its XML digest matches. Generation flags have no effect on an existing model. Missing or unverified build metadata yields null values. Replay these recordings with the original `--xml`. A stale digest stops recording before the output is opened.

At 0.768 seconds the flange has reached the stop and the CNC door is opening. Open the [recording](outputs/replay/demo.jsonl) in the viewer or render frame 24 with [Blender 5.2](https://www.blender.org/download/).

| MuJoCo | Blender Cycles |
| --- | --- |
| ![Native wrist view](outputs/replay/native/robot_wrist_camera.png) | ![Cycles wrist view](outputs/replay/cycles/robot_wrist_camera.png) |
| ![Native CNC](outputs/replay/native/cnc_machine.png) | ![Cycles CNC](outputs/replay/cycles/cnc_machine.png) |

```bash
uv run mjpython -m industrial_sim.cli --xml scenes/mujoco/scene.xml --replay outputs/replay/demo.jsonl --camera wrist
uv run python scripts/render_showcase.py --replay outputs/replay/demo.jsonl --frame 24 --views wrist cnc_machine --out runs/cycles
```

## Explore the scene

![The main lane from the entrance](outputs/stations/factory_entrance.png)

Follow the [material flow](docs/architecture.md) through 17 equipment locations. See [15 paired views and the visual review](docs/validation.md), [the source and license register](assets/ASSETS.md) and [the test results](outputs/checks/). The environment uses [MuJoCo 4.0.0](https://github.com/google-deepmind/mujoco) and was built with [mujoco-skills](https://github.com/coolbeevip/mujoco-skills).
