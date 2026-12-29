# TidyBot factory quick start

Start at the B01 input conveyor. Watch the first part trigger the photoelectric sensor and stop at the gate, then inspect it through TidyBot’s wrist camera. Run all commands from the repository root.

## 1. Open the factory

Install [Python 3.12](https://www.python.org/downloads/) and [uv](https://docs.astral.sh/uv/). The project pins MuJoCo 4.0.0 and includes the robot meshes and materials. The first dependency installation may require a network connection. Once installed, you can verify the assets and run the simulation offline.

```bash
uv sync --frozen
uv run python scripts/setup_assets.py
```

The repository includes a ready-to-run scene. If you want to rebuild it from the configuration, save any manual edits first. The following command overwrites `scenes/mujoco/scene.xml`, its companion JSON file and the station definitions.

```bash
uv run python scripts/generate_factory.py
```

On macOS, launch the interactive viewer with `mjpython`.

```bash
uv run mjpython -m industrial_sim.cli --xml scenes/mujoco/scene.xml --key line --camera robot_hero
```

On a Linux desktop, replace `mjpython` with `python` in the viewer commands. You can inspect the XML in another viewer. The project’s Python CLI provides the equipment controls and automatic feeding.

## 2. Run the conveyors

Click the viewer to give it keyboard focus. Press **1** to select B01 and **B** to start the belt. The raised gate stops the first part. Press **I** to check `detected`, `gate` and `speed` in the terminal. Press **G** to lower the gate and release the part, then **R** to reset.

| Key | Action |
| --- | --- |
| `1` / `2` | Select the B01 input conveyor or B02 output conveyor |
| `B` | Start or stop the selected belt. The default speed is 0.10 m/s |
| `-` / `+` or `=` | Decrease or increase the speed in 0.025 m/s steps, from 0.025 to 0.30 m/s |
| `G` | Raise or lower the gate. A raised gate stops parts |
| `F` / `A` | Feed one part or toggle automatic feeding. Each line has two spares. Automatic feeding waits for the inlet to clear |
| `D` | Open or close the sliding door on the C01 machining center |
| `T` / `R` | Switch to the next robot preset or reset the current one. Both reset the equipment and parts |
| `J` / `K` or `V` | Go back one view with `J` or forward with `K` or `V`. The cycle includes a free camera |
| `P` / `I` / `Q` | Pause or resume, print status in the terminal, or quit |

For a guided demonstration, append `--demo --duration 6` to the launch command. Both belts start, automatic feeding begins and the CNC door opens. The belts stop after about two seconds and the door starts closing after four seconds. All times refer to simulation time.

## 3. Choose a camera and robot pose

Run one of these commands at a time.

```bash
uv run mjpython -m industrial_sim.cli --key aisle --camera base
uv run mjpython -m industrial_sim.cli --key extended --camera wrist
```

The base camera looks forward and down the aisle. The wrist camera moves with the end effector. Both retain the official model’s mounting positions, orientations and fields of view. In the `line` pose, the fingertips sit about 20 mm above the part and the image crops its near edge. Choose `extended` for a more distant view.

| Preset | Position |
| --- | --- |
| `line` / `extended` | Inspect the end of B01 up close or from above |
| `bench` | Hold the fingertips about 60 mm above the C02 assembly fixture |
| `aisle` / `stowed` | Wait in the aisle or fold the arm |
| `charging` | Show the robot docked at F01 |

Follow the [floor plan](layout.png) from stock racks A01 and A02 through the B01 input line, C01 machining center, C02 assembly bench, B02 output line and D01 inspection station. Finished parts go to E01 and rejects to E02. Use `--camera factory_top` for a roofless overhead view or `--camera input_conveyor` to follow the parts.

## 4. Record and replay a frame

Record six seconds of equipment activity without a viewer, then replay the recording. Replay verifies the XML checksum and restores the recorded states. Keep the original XML, matching JSON file and referenced assets together.

```bash
uv run python -m industrial_sim.cli --xml scenes/mujoco/scene.xml --headless --demo --duration 6 --record runs/demo.jsonl
uv run mjpython -m industrial_sim.cli --xml scenes/mujoco/scene.xml --replay runs/demo.jsonl --camera input_conveyor
```

During replay you can change cameras, pause, print status and quit. Equipment commands are disabled. To check the recording without a window, use `python` in the second command and add `--headless`.

Frame numbers start at zero. Frame 24 of this demonstration is at 0.768 seconds. Capture three views at that instant and check their calibration, depth and instance IDs.

```bash
uv run python scripts/render_preview.py --replay runs/demo.jsonl --frame 24 --views robot_hero base wrist --out runs/native
uv run python scripts/validate_cameras.py --folder runs/native --subset --output runs/cameras.json
```

The `runs/native/` directory contains RGB images and `calibration.json` with timestamps, resolution, camera poses, intrinsics and clipping planes. The `truth/` subdirectory holds the following files.

| File | Contents |
| --- | --- |
| Per-camera NPZ files | Optical-axis depth in meters (`depth_m`), geometry IDs (`geom`) and rigid body IDs (`body`). Background IDs are −1 |
| `instances.json` | ID-to-name mappings |
| `snapshot.json` | Physics state at capture time |

To capture every camera, omit `--views` and its camera names, then omit `--subset` during validation. Offscreen capture still requires a working graphics context.

## 5. Render the same frame in Blender

Install [Blender 5.2](https://www.blender.org/download/). If the launcher cannot find it, set `BLENDER` to the full path of the executable. The build command replaces `scenes/blender/factory.blend`, so save any manual edits elsewhere first. Use the same scene configuration as the recording.

```bash
uv run python scripts/build_blender.py
uv run python scripts/render_showcase.py --replay runs/demo.jsonl --frame 24 --views robot_hero base wrist --renderer cycles --resolution 1920x1080 --out runs/blender
```

For a quick preview, use `--renderer eevee`. To run Cycles on the CPU, add `--cpu`. Both renderers use the same recorded body poses. Compare silhouettes, occlusion and image positions. Lighting and material appearance will differ.

## 6. Try other layouts and verify the scene

```bash
uv run mjpython -m industrial_sim.cli --scene workcell_minimal
uv run mjpython -m industrial_sim.cli --scene factory_realistic --quality high
uv run python scripts/generate_factory.py --config factory_randomized --seed 42
uv run python scripts/validate_scene.py
uv run pytest -q
```

The `workcell_minimal` layout retains just B01 and C02 for quick checks. Other choices include `factory_default`, `factory_clean`, `factory_realistic`, `factory_randomized` and `warehouse`. Quality settings are `low`, `balanced` and `high`. Use `--xml` to load a specific file. Omit it to generate a scene from the selected layout, quality and seed.

The validator checks the default factory and writes the [physics report](../outputs/checks/physics.json). The [station registry](../scenes/definitions/stations.json) lists positions, operating areas and suggested docking poses. See the [asset register](../assets/ASSETS.md) for versions and licenses.

This phase covers equipment motion, physical contact and static robot poses. Switching presets resets the robot directly. Autonomous navigation, grasping and transfer between stations are outside this phase. The base uses three planar degrees of freedom, and its wheels are visual details. The model cannot measure wheel slip or obstacle climbing. The charging dock demonstrates positioning only.
