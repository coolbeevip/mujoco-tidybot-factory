# Validation and visual review

The published run used an Apple M1 Pro with 32 GiB memory, macOS 15.7.3 arm64, Python 3.12.12, uv 0.7.3, MuJoCo 4.0.0, NumPy 2.4.4 and Blender 5.2.1 LTS. See [locked packages](../uv.lock) and the [model contract](../scenes/mujoco/training_contract.json). All screenshots below come from the simulation or its Blender reconstruction.

## Verified

| Check | Observed result |
| --- | --- |
| Offline inputs | 30 original Menagerie files, two component licenses and seven material files passed hash checks. Both upstream XML models and the integrated factory loaded |
| 60-second run | 30,000 steps at 2 ms with both belts powered. No simulator warnings, all ten parts retained, maximum sampled penetration 0.432 mm at 40 ms intervals |
| Equipment | Both lines passed feed interlock, two-speed transport, stop, coasting, release and off-belt checks. C01 travelled 0.96 m and returned |
| Falling parts | The test carton fell 50.03 mm in 100 ms. It rested on the table and all eight corners fit inside E02 in separate trials |
| Static access | 17 clear stowed docks. The 16 non-charging stations yielded 13 geometric approach solutions, 10 collision-free at the tested lower height |
| Camera buffers | 22 views, 6,861 of 7,002 sampled rays matched ID and depth. Base matched 380/380 and wrist 382/382 |
| Two renderers | All 92 body transforms, 312 moving or sampled visual transforms, light states and 22 projections checked per replay sample. All 24 sampled states passed |
| Reproduction | Seed 42 repeated exactly. Seed 43 changed the randomized model. All three quality levels had identical task fingerprints and zero qpos difference after 180 steps |
| Deliverables | Packed Blender scene reopened. Cycles Metal, a CPU wrist render and an Eevee preview ran. The MP4 contains 800 frames at 25 fps, 1280 × 720 |

The lower approaches passed for A01, A02, B01, B02, C01 with the door open, C02, D01, E01, G01 and H01. The low poses at A03, E03 and E02 met the bin walls. Raising the observation points by 150 mm cleared them. The sampled solutions did not establish access to the three background mills. F01 received a docking check only. The six inspection presets also passed 500 steps each with no unintended robot contacts.

[Physics and variant results](../outputs/checks/physics.json) · [Camera rays](../outputs/checks/cameras.json) · [Moving snapshot](../outputs/checks/replay.json) · [Replay alignment](../outputs/replay/alignment.json)

### Powered stops

The flat belt and exit sections use a sliding coefficient of 0.30 with priority 1 so the stock material cannot raise it during mixing. Impedance rises from 0.01 to 0.99 over 0.2 mm with a 20 ms time constant and damping ratio 1. These settings model a low-backpressure belt and have no hardware calibration. The drums, gate, workpieces, solver and 2 ms timestep retain their original settings.

The physics suite drives both lines at 0.10, 0.20 and 0.30 m/s in separate trials. Allow one second for transport and impact, then sample each physics step for one second. Each leading part must stay within a 0.1 mm span on each world axis, keep vertical RMS speed at or below 1 mm/s and maintain contact with each of the gate and belt in at least 99% of samples. Incoming stock can cause later transients. The 60-second accumulation check measures retention and sampled penetration separately.

For an independent comparison with a sibling checkout of [mujoco-skills](https://github.com/coolbeevip/mujoco-skills), run the [acceptance plan](../configs/powered_hold.json) from the factory root. It drives the flat surfaces at 0.10 m/s without feeding, samples both endpoints of the hold, bounds total RMS speed and verifies release at 2, 1 and 0.5 ms.

```bash
uv run python ../mujoco-skills/skills/mujoco/scripts/mujoco_acceptance.py scenes/mujoco/scene.xml --key line --plan configs/powered_hold.json --out runs/hold.json
```

At 2 ms the B01 flange previously moved through a 0.576 mm vertical span and touched the belt in 24.8% of samples. With the updated belt both leading parts stayed below 0.001 mm vertical span and maintained both contacts in every sample at all three timesteps. The separate line tests cover coasting, interlocks and discharge.

### Projection and timing

At 1920 × 1080 the initial [projection test](../outputs/blender/alignment.json) measured 0.000151 px mean and 0.001068 px maximum error using Blender’s projection function and the MuJoCo camera matrices. The replay sampled every eighth record from 0 to 5.888 seconds. Its maximum was 0.001514 px. Body origins agreed within 0.00000032 m. The largest sampled geom difference was 0.0000121 m, including small Blender-only offsets to separate coincident paint layers. Defaults are 0.08 px and 0.00002 m. These compare transforms and projection mathematics. Rasterized visibility, light and edge sampling differ.

The independent native check uses a 23 × 17 ray grid with uniform 3 × 3 ID patches. It requires at least 15 matches, 90% ID agreement and 95% of ID matches within 1 mm plus 0.2% of axial depth. macOS OpenGL warned that ARB_clip_control was unavailable. Depth figures apply to sampled surfaces only.

### Performance on the test Mac

The balanced model loaded in 0.107 s in the full run. Its 4,187 geoms include 858 colliders. It has 58 meshes, 137,204 mesh triangles and 6,191,901 decoded texture bytes. The headless 60 s run took 15.32 s, or 3.92× real time.

| Quality | Geoms | Mesh triangles | Decoded texture bytes | Native RGB frames/s |
| --- | ---: | ---: | ---: | ---: |
| Low | 2,122 | 137,186 | 6,003,726 | 54.31 |
| Balanced | 4,187 | 137,204 | 6,191,901 | 15.18 |
| High | 4,187 | 137,204 | 6,191,901 | 14.97 |

[Offscreen rates](../outputs/checks/performance.json) include 16 physics steps per 960 × 540 RGB readback, 10 warmups, then 90 frames with no disk I/O. The passive viewer accepted 108.2 sync calls per second. Display refresh was not measured. Low removes nonessential detailing and shadow casting. High increases antialiasing and Blender bevel and cylinder subdivisions, retaining the same source textures. The six 1080p Cycles images used 36 samples and took 10.9–40.5 s each. The [other nine](../outputs/stations/alignment.json) used 18 samples at 1280 × 720 and took 5.5–10.2 s each. These measurements depend on GPU load.

## Visual iterations

The reference supplied for this project shows a machined part near a green belt end, a white arm, a dark mobile base, blue stock shelves and a guarded CNC station. The review used seed 42 and physical dimensions from the official robot. The reference was used for visual comparison only. The real base is lower and the simulated hall ends sooner. Aisle and access clearances take priority over additional background machines.

| Review | Earlier render | Correction and verification |
| --- | --- | --- |
| 1 · Proportion | ![Initial crop](iterations/01-crop.png) | The first camera cut off the base. Widened the field, lowered the target and checked the rack, gate and full chassis in the [second framing](iterations/02-layout.png) |
| 2 · Structures and sight lines | ![Initial base](iterations/01-base.png) | The low camera saw only feet. Added a front crossbar plate and corrected inverted label UVs. Shifted the B01 dock 100 mm closer, reduced wrist tilt to 0.22 rad and retested all contacts. [Base result](../outputs/native/robot_base_camera.png) |
| 3 · Materials and light | ![Initial Cycles light](iterations/03-light.png) | White housings and epoxy reflected too much overhead light. Reduced ceiling power, shifted exposure by −1.15 EV and strengthened side lighting. Checked [second lighting pass](iterations/04-finish.png) |
| 4 · Close inspection | ![Final hero](../outputs/blender/robot_hero.png) | Separated coplanar paint at lane crossings, added coating texture, belt weave and mounting hardware. Checked both camera feeds and the [flange stopped at 0.768 s](../outputs/replay/cycles/robot_wrist_camera.png) |

### Matched views

The six core views are shown side by side at time zero. Follow each image link for the full resolution. The initial wrist view clips the near edge of the moving target. The [detector arrival frame](../outputs/replay/native/robot_wrist_camera.png) exposes the full bore and four mounting holes.

| Camera | Native | Cycles |
| --- | --- | --- |
| robot hero | ![Native robot hero](../outputs/native/robot_hero.png) | ![Cycles robot hero](../outputs/blender/robot_hero.png) |
| factory overview | ![Native factory overview](../outputs/native/factory_overview.png) | ![Cycles factory overview](../outputs/blender/factory_overview.png) |
| factory eye level | ![Native factory eye level](../outputs/native/factory_eye_level.png) | ![Cycles factory eye level](../outputs/blender/factory_eye_level.png) |
| input conveyor | ![Native input conveyor](../outputs/native/input_conveyor.png) | ![Cycles input conveyor](../outputs/blender/input_conveyor.png) |
| robot wrist camera | ![Native robot wrist camera](../outputs/native/robot_wrist_camera.png) | ![Cycles robot wrist camera](../outputs/blender/robot_wrist_camera.png) |
| robot base camera | ![Native robot base camera](../outputs/native/robot_base_camera.png) | ![Cycles robot base camera](../outputs/blender/robot_base_camera.png) |
| factory top | [Native](../outputs/native/factory_top.png) | [Cycles](../outputs/stations/factory_top.png) |
| factory entrance | [Native](../outputs/native/factory_entrance.png) | [Cycles](../outputs/stations/factory_entrance.png) |
| output conveyor | [Native](../outputs/native/output_conveyor.png) | [Cycles](../outputs/stations/output_conveyor.png) |
| cnc machine | [Native](../outputs/native/cnc_machine.png) | [Cycles](../outputs/stations/cnc_machine.png) |
| assembly station | [Native](../outputs/native/assembly_station.png) | [Cycles](../outputs/stations/assembly_station.png) |
| quality inspection | [Native](../outputs/native/quality_inspection.png) | [Cycles](../outputs/stations/quality_inspection.png) |
| material warehouse | [Native](../outputs/native/material_warehouse.png) | [Cycles](../outputs/stations/material_warehouse.png) |
| charging station | [Native](../outputs/native/charging_station.png) | [Cycles](../outputs/stations/charging_station.png) |
| industrial details | [Native](../outputs/native/industrial_details.png) | [Cycles](../outputs/stations/industrial_details.png) |

## Limits and unverified behavior

- **Implemented, unverified** · Linux is supported by the code paths but was not exercised on this Mac. The recorded checks cover specific configurations and seeds. They do not establish all possible clearances or production safety.
- **Outside phase one** · The presets reposition the robot directly. There is no autonomous transfer, grasp controller, SLAM, machine cutting, battery simulation or wheel-contact model. The part feeder has two spare blanks per line and no infinite recycling.
- **Host behavior** · One optional benchmark launch crashed in the macOS GLFW display query after the physics suite. The interactive demo passed separately. Starting the viewer benchmark first also passed the complete suite. If display initialization fails, use the headless commands until a graphical session is available.

## Repeat the checks

```bash
uv run python scripts/setup_assets.py
uv run pytest -q
uv run python scripts/validate_scene.py
uv run python scripts/validate_cameras.py
uv run python scripts/benchmark_preview.py
uv run python scripts/render_showcase.py --check-only --replay outputs/replay/demo.jsonl --stride 8 --out runs/verify
```

For the optional macOS viewer benchmark use `uv run mjpython scripts/validate_scene.py --viewer`. The validation scripts refresh the machine-specific reports and regenerate the contract on successful physics checks.
