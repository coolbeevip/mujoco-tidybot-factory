# Building and recording the factory

![Factory plan with approach points and clearances](layout.png)

The hall measures 18 × 14 × 5.5 m. The origin is at floor centre. North is +Y, up is +Z and the main aisle is 2.4 m wide. Use SI units, radians and scalar-first quaternions. The station table stores yaw in degrees as a convenience for layout authors. The builder converts it once on input.

## Material flow

A01 and A02 hold raw stock. A03 stages it beside B01. B01 feeds a simulated inspection stop. C01 exposes a vise through its sliding door. C02 has an assembly fixture. B02 presents finished parts to D01, with separate E01 shelving, E02 reject bin and E03 cart. F01 is the charging dock, G01 the electrical cabinet and H01 the service chest. M01 through M03 represent adjacent machine housings. R01 is the marked route. Transfers between stations are future robot tasks.

[Station records](../scenes/definitions/stations.json) store world position, orientation, envelopes, docking and observation poses, operation volumes, interaction names and each line’s five physical parts. The [access check](../scenes/definitions/access.json) rasterizes the hall at 5 cm and checks final approach sweeps. Empty-base connectivity cannot certify a trajectory with an extended arm.

## Rebuild

Edit [factory.json](../configs/factory.json) for room size, stations, line dimensions, cameras, lighting and timestep. Each station row contains type, X, Y, yaw in degrees, width, depth and working height. Equipment-specific dimensions such as rack bays, CNC panels and guard openings live in the builders. Keep the operating faces in [layout.py](../src/industrial_sim/layout.py) aligned when changing these assemblies. Materials use sRGB hex, metallic, roughness and optional opacity and emission in [materials.json](../configs/materials.json).

```bash
uv run python scripts/generate_factory.py
uv run python scripts/build_blender.py
uv run python scripts/render_preview.py --out runs/native
uv run python scripts/render_showcase.py --renderer cycles --resolution 1920x1080 --samples 36 --out runs/cycles
uv run python scripts/showcase.py --output runs/tour.mp4
```

Generation overwrites the standard MJCF, adjacent JSON and definitions. The Blender build overwrites the designated blend file. Save hand edits elsewhere first. Set `BLENDER` to the executable if it is outside PATH and the default macOS location. Cycles uses Metal on compatible Macs, with CPU fallback. Use `--cpu` to force CPU or `--renderer eevee` for a preview. The silent movie uses FFmpeg with libx264. On macOS use the regular Python executable for offscreen capture and Blender launch.

| Preset | Contents |
| --- | --- |
| factory_default | Standard balanced layout |
| factory_clean | Removes carts and secondary mills |
| factory_realistic | Full equipment with more side daylight |
| factory_randomized | Seeded cart offsets, part positions, light intensity and tote color |
| workcell_minimal | B01 and C02 on a floor slab |
| warehouse | Storage racks, carts, reject bin and charging dock |

Non-default builds create sibling files. The default camera set contains room views which may point at an empty station in a reduced scene. For example, use the following commands for both backends of the same variant.

```bash
uv run python scripts/generate_factory.py --config factory_randomized --seed 42
uv run python scripts/build_blender.py --xml scenes/mujoco/factory_randomized.xml --blend runs/random.blend --out runs/random
uv run python scripts/render_showcase.py --xml scenes/mujoco/factory_randomized.xml --blend runs/random.blend --views input_conveyor --out runs/random
```

## From contacts to pixels

1. The [adapter](../src/industrial_sim/robot.py) reads the original TidyBot file, scopes its materials, resolves meshes and expands controls and poses to the assembled joint layout. The empty base has planar X, Y and yaw. A static inverse-kinematic solution places open pads above B01 and C02. The inset rollers are cosmetic.
2. Each line has separate moving-contact belt sections and powered drums. Only these surfaces receive velocity. The detector reads the outlet, and the slide actuator lowers the gate. Blank release is a discrete, occupancy-gated placement from a two-part magazine. After release, contact and friction govern the free body. The [part catalog](../src/industrial_sim/parts.py) supplies mass, analytical inertia, sliding friction, dimensions, placement centres and grip axes. Compound colliders preserve bores.
3. The CLI runs physics separately from the passive viewer. The Python loop owns equipment commands. Loading [scene.xml](../scenes/mujoco/scene.xml) directly in a general viewer provides the assembly and keyframes. Use the CLI for feeding, belt phase, detector lights and door commands.
4. The [bridge](../src/industrial_sim/bridge.py) exports mesh vertices, triangles, UVs, local geom frames and world body transforms to a separate Blender process. Each body has a single world-space parent object. Child geometry receives only its local transform. Blender builds shared bevelled meshes, linked PBR materials, overhead emitters, area lights, window fill, painted panels, fasteners and coating roughness. The closed roof is hidden for plan and overview. All textures are packed.
5. A recording stores time, key, controls, qpos, qvel, warm starts, actuator states, gate and lamp inputs, belt travel, roller angles and the XML digest. Restoration runs forward kinematics at each recorded sample. The bridge exports the resulting body and camera poses, lamps, roller geometry and shader travel. Blender applies these without integrating dynamics. To render successive states omit `--frame` and set `--stride`. Output frames follow the recorded timestamps, including resets.

## Data contract

```bash
uv run python -m industrial_sim.cli --xml scenes/mujoco/scene.xml --headless --demo --duration 6 --record runs/demo.jsonl
uv run python scripts/render_preview.py --replay runs/demo.jsonl --frame 24 --out runs/observations
uv run python scripts/validate_cameras.py --folder runs/observations --output runs/camera_check.json
uv run python scripts/render_showcase.py --replay runs/demo.jsonl --stride 8 --check-only --out runs/alignment
```

RGB PNGs and [calibration](../outputs/native/calibration.json) use the same simulation time. Keep [truth](../outputs/native/truth/) separate from policy inputs. Each NPZ contains `depth_m` along the camera optical axis, plus integer `geom` and `body` maps. Mask out negative IDs. Resolve IDs with the [per-build lookup](../outputs/native/truth/instances.json). Across builds use names, as optional visual details may change numeric indices. Blender objects carry matching `instance_id` and `geom_id` properties.

Camera coordinates are right, down, forward for projection and right, up, backward in Blender. For a world point subtract the camera position and apply the transpose of `rotation_RDF_to_world`. Multiply by K and divide X and Y by Z. The image origin is the upper left, pixel centres are half-integers and the principal point is (width/2, height/2). Focal length is height divided by twice the tangent of half the vertical field of view. Output resolution is selectable, including the shared 16:9 capture for the official cameras. Keep the aspect ratio fixed for comparisons.
