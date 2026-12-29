# Factory asset register

Run `uv run python scripts/setup_assets.py` from the repository root to verify the 39 bundled source files and compile both original Stanford scenes offline. The check reads the manifests and fails on missing files or changed bytes. Restore a failed asset from the same repository revision before rebuilding.

## Stanford TidyBot

The [official MuJoCo Menagerie package](https://github.com/google-deepmind/mujoco_menagerie/tree/0b8773ab17a2472e819ac366cd9f73d4df352435/stanford_tidybot) is pinned to `0b8773ab17a2472e819ac366cd9f73d4df352435`. The 30 upstream files in [stanford_tidybot/](stanford_tidybot/) are unchanged. The [manifest](stanford_tidybot/source.json) lists upstream Git blob IDs and SHA-256 checksums. Two additional files preserve the component licenses from that same revision. Keep these notices with redistributed models and derivatives.

| Component | Creator and source | License | Factory use |
| --- | --- | --- | --- |
| TidyBot mobile base | Jimmy Wu and collaborators, Stanford Interactive Perception and Robot Learning Lab · [model and citation](stanford_tidybot/README.md) | [MIT](stanford_tidybot/LICENSE) | Planar `base_link`, enclosure, mount and forward camera |
| Kinova Gen3 | Kinova Inc. · [Menagerie Gen3](https://github.com/google-deepmind/mujoco_menagerie/tree/0b8773ab17a2472e819ac366cd9f73d4df352435/kinova_gen3) | [BSD 3-Clause](stanford_tidybot/kinova_gen3.LICENSE) | Seven-axis arm, wrist and vision housing |
| Robotiq 2F-85 | ROS-Industrial · [Menagerie 2F-85](https://github.com/google-deepmind/mujoco_menagerie/tree/0b8773ab17a2472e819ac366cd9f73d4df352435/robotiq_2f85) | [BSD 2-Clause](stanford_tidybot/robotiq_2f85.LICENSE) | Two coupled linkages and open gripper pads |

[The adapter](../src/industrial_sim/robot.py) resolves mesh paths relative to the generated XML, scopes material names, gives unnamed geoms stable names and consolidates the original solver options. The full robot uses 20 STL meshes with 132,904 compiled triangles before instancing. The meshes retain their upstream scale, normals and local frames. Coordinates use metres and radians, with +Z up and +X forward in the base frame.

The bumper spans approximately 481.4 mm on each side. Four inset tires and hubs fill the 26.6 mm clearance below it. These and the side nameplate are massless visual details. The base moves on the original `joint_x`, `joint_y` and `joint_th` axes. The model cannot predict tire slip, suspension motion, tipping or wheel contact forces.

The assembly preserves the original 18 robot joints, 11 actuators, tendon, linkage constraints and `pinch_site`. Arm joints 2, 4 and 6 are limited to ±2.24, ±2.57 and ±2.09 radians. The remaining four arm joints rotate continuously. The gripper uses `fingers_actuator` in the 0–255 command range. The static presets use the open setting. Existing position servos offset the static gravity load.

| Camera | Parent | Original resolution | Vertical field of view |
| --- | --- | --- | --- |
| `base` | `base_link` | 640 × 360 | 52.233845° |
| `wrist` | `bracelet_link` | 640 × 480 | 41.837927° |

The upstream `home` and `retract` keyframes remain in [tidybot.xml](stanford_tidybot/tidybot.xml). The factory rebuilds full-length initial states by joint and actuator name so unrelated equipment and free parts retain their own initial states. `aisle` uses the home arm pose. `stowed` and `charging` use the retracted arm. `line`, `extended` and `bench` use a static elbow-up solution for the midpoint of the two distal pad edges. This point differs from the original `pinch_site`. The poses check clearance and camera views. They do not demonstrate navigation or grasping.

## Materials

| Source | Version and license | Local maps and use |
| --- | --- | --- |
| [Poly Haven · Wood Table 001](https://polyhaven.com/a/wood_table_001) | 1K · CC0 1.0 | [Source URLs and hashes](materials/wood/source.json) · wood crate panels |
| [ambientCG · Concrete034](https://ambientcg.com/view?id=Concrete034) | 1K · CC0 1.0 | [Source URL and hashes](materials/concrete/source.json) · factory floor substrate |

The original sets contain color, OpenGL normal and roughness maps. Use sRGB for color and linear data for normal and roughness. [The native material builder](../src/industrial_sim/finishes.py) converts the color maps to PNG and applies the [factory palette](../configs/materials.json). The concrete is tinted for the sealed floor finish. Contact parameters are specified separately from the textures.

## Factory geometry and generated images

The project authors generate the [hall and storage](../src/industrial_sim/hall.py), [machines](../src/industrial_sim/stations.py), [conveyors](../src/industrial_sim/lines.py), [workpieces](../src/industrial_sim/parts.py), belt weave and equipment labels from the repository source under the [project license](../LICENSE). The files under `native/` are generated material and nameplate images. Rebuild them from the same source, configuration and locked dependencies. Dimensions and instance frames come from the [factory configuration](../configs/factory.json) and [station registry](../scenes/definitions/stations.json).
