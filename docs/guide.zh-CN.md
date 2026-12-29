# TidyBot 精密零件工厂快速上手

第一次运行，建议先在 B01 输入线观察零件随传送带移动、触发光电传感器并被挡板拦下，再切到机器人腕部查看零件。下文命令均在本项目根目录执行。

## 1. 打开工厂

使用 Python 3.12 和 uv。项目锁定 MuJoCo 4.0.0。首次安装依赖可能需要联网。机器人和材质已随项目提供，安装完成后可离线检查和仿真。

```bash
uv sync --frozen
uv run python scripts/setup_assets.py
uv run python scripts/generate_factory.py
```

生成器会重写默认的 `scenes/mujoco/scene.xml` 和配套 JSON。如果已经手动编辑过这些文件，请先另存。使用已有场景时，可以跳过生成步骤。

在 macOS 上用 `mjpython` 打开原生交互窗口。

```bash
uv run mjpython -m industrial_sim.cli --xml scenes/mujoco/scene.xml --key line --camera robot_hero
```

在 Linux 图形桌面上，把交互命令里的 `mjpython` 换成 `python`。直接用其他查看器打开 XML 可以检查模型，下面的设备按键和上料逻辑由本项目的 Python 程序提供。

## 2. 让零件移动

用鼠标点击仿真窗口获取键盘焦点。按 **1** 选中 B01，再按 **B** 开带。挡板初始升起，首件接近末端时会被挡住。按 **I** 在终端查看 `detected`、`gate` 和 `speed`，再按 **G** 降下挡板放行。按 **R** 回到初始状态。

| 按键 | 操作 |
| --- | --- |
| `1` / `2` | 选择 B01 输入线或 B02 输出线 |
| `B` | 启停所选传送带，默认速度 0.10 m/s |
| `-` / `+` 或 `=` | 每次调速 0.025 m/s，运行范围 0.025～0.30 m/s |
| `G` | 升降挡板，升起时拦截零件 |
| `F` / `A` | 手动上料一次或切换自动上料。每条线有两个备用件，入口受阻时等待 |
| `D` | 开关 C01 加工中心滑门 |
| `T` / `R` | 切换到下一预设或重置当前预设。两者都会重置设备和物料 |
| `J` / `K` 或 `V` | 上一视角或下一视角，循环包含自由视角 |
| `P` / `I` / `Q` | 暂停或继续、向终端输出状态、退出 |

想直接看设备演示，可在启动命令末尾加 `--demo --duration 6`。两条传送带启动并自动上料，加工中心开门。约 2 秒后停带，约 4 秒后开始关门。时间均为仿真时间。

## 3. 选择视角和姿态

```bash
uv run mjpython -m industrial_sim.cli --key aisle --camera base
uv run mjpython -m industrial_sim.cli --key extended --camera wrist
```

每次运行一条。底盘相机 `base` 向前下方观察通道，腕部相机 `wrist` 随末端运动。两者保留官方安装位姿和视场角。`line` 时夹爪距零件顶面约 20 毫米，腕部画面会裁掉部分零件边缘。切换到 `extended` 可以从更远处观察。

| 预设 | 位置或用途 |
| --- | --- |
| `line` / `extended` | B01 末端近距离检查或抬高观察 |
| `bench` | C02 装配台，指尖位于工装上方约 60 毫米 |
| `aisle` / `stowed` | 通道待机或机械臂收纳 |
| `charging` | F01 充电站停靠展示 |

查看[工厂平面图](layout.png)了解工位布局。物料流向为原料区 A01/A02 → 输入线 B01 → 加工 C01 → 装配 C02 → 输出线 B02 → 质检 D01 → 成品 E01 或不良品 E02。可用 `--camera factory_top` 查看隐藏屋顶的俯视图，或用 `--camera input_conveyor` 观察输送。

## 4. 录制和回放同一帧

以下命令无需打开窗口即可录制 6 秒设备状态。回放会恢复各帧状态并核对 XML 的校验值。请保存录制时的 XML、同名 JSON 和引用的资源。

```bash
uv run python -m industrial_sim.cli --xml scenes/mujoco/scene.xml --headless --demo --duration 6 --record runs/demo.jsonl
uv run mjpython -m industrial_sim.cli --xml scenes/mujoco/scene.xml --replay runs/demo.jsonl --camera input_conveyor
```

回放时可以切换视角、暂停、查看状态和退出。设备命令不参与回放。只想检查录制结果时，第二条命令可改用 `python` 并加 `--headless`。

从刚才的轨迹取第 24 号记录。帧编号从 0 开始，这段演示中的第 24 号记录对应约 0.768 秒。

```bash
uv run python scripts/render_preview.py --replay runs/demo.jsonl --frame 24 --views robot_hero base wrist --out runs/native
uv run python scripts/validate_cameras.py --folder runs/native --subset --output runs/cameras.json
```

`runs/native/` 中包含 RGB 图像和 `calibration.json`，后者记录时间、分辨率、相机位姿、内参和裁剪范围。`truth/` 下的 NPZ 文件保存米制光轴深度 `depth_m`、几何体编号 `geom` 和刚体编号 `body`，背景编号为 -1。`instances.json` 提供名称映射，`snapshot.json` 保存物理状态。去掉 `--views` 可以采集全部视角，校验时也去掉 `--subset`。无窗口采集仍需可用的图形渲染环境。

## 5. 用 Blender 渲染

安装 Blender 5.2。如果系统找不到 Blender，可将环境变量 `BLENDER` 设为可执行文件的完整路径。在同一套场景配置下先生成工程，再渲染上面的第 24 号记录。

```bash
uv run python scripts/build_blender.py
uv run python scripts/render_showcase.py --replay runs/demo.jsonl --frame 24 --views robot_hero base wrist --renderer cycles --resolution 1920x1080 --out runs/blender
```

默认工程为 `scenes/blender/factory.blend`。修改模型后先另存，再重新生成。快速预览可以选 `--renderer eevee`，Cycles 可以加 `--cpu`。两端使用同一时刻的刚体姿态。光照和材质算法不同，比较时应关注物体轮廓、遮挡和投影位置。

## 6. 切换配置与验收

```bash
uv run mjpython -m industrial_sim.cli --scene workcell_minimal
uv run mjpython -m industrial_sim.cli --scene factory_realistic --quality high
uv run python scripts/generate_factory.py --config factory_randomized --seed 42
uv run python scripts/validate_scene.py
uv run pytest -q
```

`workcell_minimal` 只保留 B01 和 C02 工位，适合快速检查。还可选择 `factory_default`、`factory_clean`、`factory_randomized` 和 `warehouse`。质量档为 `low`、`balanced`、`high`。使用 `--xml` 时直接加载指定文件。要按场景名称、质量和种子重新生成，请省略 `--xml`。

默认物理报告写入 `outputs/checks/physics.json`。工位位置、操作面和建议停靠位见[工位注册表](../scenes/definitions/stations.json)，资产版本与许可见[资产清单](../assets/ASSETS.md)。

本阶段验证设备动作、接触和静态姿态。切换预设会直接重置机器人，工位间没有自主导航或抓取搬运策略。底盘采用平面三自由度模型，轮子只用于展示，无法据此评估轮胎打滑或越障能力。充电位仅展示停靠状态。
