# MuJoCo 移动机械臂仿真

`sim/` 负责在 MuJoCo 中运行和验证移动机械臂的完整流程。它模拟差速底盘、UR5e、Robotiq 2F-85 夹爪、相机和二维雷达，可以演示从 A 台取蓝盒、运到 B 台并放入托盘，也可以单独运行探索建图、按文本找目标取放，以及两套导航的批量对比。

仿真可直接用 Python 启动。场景、传感器和执行器由 MuJoCo 提供，底盘位姿直接取自仿真状态，作为理想里程计。实机的 ROS 2 启动、Nav2、MoveIt 及设备接线见 [ROS 说明](../ros/README.md)。

## 入口和用途

| 入口 | 负责什么 | 输出 |
|---|---|---|
| [`python -m sim.demo`](demo.py) | 向预设的 A/B 工位导航。到 A 台后用 RGB-D 定位蓝盒并抓取，到 B 台后按预设放置点放下。支持 `classic`、`visual` 和故障注入。 | JSON 任务报告。可录制 A 台的 `.npz`，`classic` 还可导出地图。 |
| [`python -m sim.task`](task.py) | 执行「把蓝盒放进托盘」。工位和物体位置随种子变化，先用相机找蓝盒和绿色托盘再停车取放。支持 `classic` 和 `visual`。 | JSON 报告，包含目标观测、失败阶段和物理判定。 |
| [`python -m sim.explore`](explore.py) | 从空白栅格出发，用四向深度建图，沿已观测的可通行区域驶向未知区域边缘。新观测使路线失效时停车重选。 | `.pgm`、`.yaml` 地图和 JSON 摘要，包含已观测格数、到达点、重规划次数及停止原因。 |
| [`python -m sim.benchmark`](benchmark.py) | 重复调用 `demo.run()`，用相同的种子对比正常取放和故障场景。 | JSON 汇总，包含各模式的成功率、故障检查结果和逐次报告。 |

## 代码结构和调用关系

```text
benchmark.main() → demo.run() → demo.perform()
task.run() → task_scene.make_task_scene() → Robot
task.run() → task._execute()

demo.perform()、task._execute()
  ├─ 导航到站 → Drive 或 VisualDrive
  │              task 的 classic 模式复用 explore._follow_route()
  │              task 的 visual 模式由 VisualTaskNavigation 搜索并停靠
  ├─ 工位取放 → sensors → 目标三维位置 → Robot 的机械臂与夹爪
  └─ 物理评分 → Evaluation

explore.run() → GridMap.frontier_route() 选路线 → _follow_route() → Drive
Drive 与 VisualDrive 共用 guarded_step()
  → sensors.scan() 和 gate_velocity() 检查速度 → Robot.wheels() / advance()
```

| 文件 | 主要类和函数 | 职责 |
|---|---|---|
| [`scene.xml`](scene.xml)、[`assets/`](assets/) | MJCF 场景与模型 | 定义底盘、车轮、相机、雷达位置、A/B 台、托盘和障碍物。场景挂载 UR5e，UR5e 模型再挂载 Robotiq 夹爪。 |
| [`robot.py`](robot.py) | `Robot.__init__()`、`wheels()`、`advance()` | 加载场景，创建 `MjModel` 和 `MjData`，按种子扰动蓝盒初始位置。将底盘线速度和角速度换算成左右轮目标转速，并推进物理仿真。 |
| [`robot.py`](robot.py) | `ik()`、`move_joints()`、`move()`、`grip()`、`pad_contacts()`、`stow()` | 用阻尼雅可比逆运动学将 `base_link` 下的目标转换为六轴关节角，插值执行并校验末端误差。管理夹爪开合、两侧指垫接触检查，以及运输前收臂。 |
| [`sensors.py`](sensors.py) | `observe_depth_map()`、`scan()` | 把四向相机深度图的中间行投影为平面距离，更新占据栅格。另从 `laser` 位置发射水平射线，生成供底盘停车保护和录制使用的模拟雷达数据。 |
| [`sensors.py`](sensors.py) | `rgbd_frame()`、`camera_frame()`、`mask_points()`、`estimate_pick()` | 从工位相机 `rgbd` 采集对齐的 RGB 和深度、内参及光学系到 `base_link` 的外参。`camera_frame()` 同时附带一帧雷达。`mask_points()` 将掩码内有效深度反投影为三维点，`estimate_pick()` 用盒子顶面的点估算抓取位置。 |
| [`navigation.py`](navigation.py) | `pose()`、`Drive.waypoint()`、`VisualDrive.waypoint()`、`VisualDrive.policy_step()` | 读取二维底盘位姿，把航点或相对目标转换为候选线速度和角速度。`Drive` 可边跟踪航点边更新地图。`VisualDrive` 从 `drive_depth` 取图并调用策略，在到站末段原地对准朝向。 |
| [`navigation.py`](navigation.py) | `Drive.guarded_step()`、`gate_velocity()` | 共用的底盘速度出口。雷达数据缺失、无效、超时，或障碍进入预计的底盘扫掠区域时，把候选速度清零。之后发车轮指令、推进仿真并统计行驶距离、拦截和底盘碰撞采样。 |
| [`demo.py`](demo.py) | `run()`、`perform()` | 创建机器人、渲染器和导航驱动，依次执行到 A 台、识别、抓取、收臂、运输和放置。记录阶段事件，退出时把目标轮速归零。 |
| [`explore.py`](explore.py) | `run()`、`_seed_robot_footprint()`、`_follow_route()` | 初始化地图并补上车体下方的相机盲区，选择可达前沿，沿途检查新地图和下一步预测位置。停车后保存地图。 |
| [`task.py`](task.py)、[`task_scene.py`](task_scene.py) | `task.run()`、`_locate()`、`_find_and_dock()`、`_execute()`、`make_task_scene()` | 构造随机偏移的工位并给托盘设置绿色。蓝盒用目标分割，托盘用颜色筛选，两者都结合深度定位。`_execute()` 共用取放流程，到站后重新拍摄以确定抓取和放置点。 |
| [`task_visual.py`](task_visual.py) | `VisualTaskNavigation.find_and_dock()`、`_sweep()`、`_travel()` | 为视觉文本任务转动观察、按深度挑短距离目标、避开重复探查的位置，并在接近目标时刷新观测，必要时重新选停靠点。 |
| [`evaluation.py`](evaluation.py) | `Evaluation.sample()`、`result()` | 从 MuJoCo 的蓝盒真值和接触数据判定双指抬起、携带到 B 台、最终静置在托盘。评分数据用于验收报告，抓取和导航目标来自各自的任务配置或传感器观测。 |
| [`benchmark.py`](benchmark.py) | `main()` | 按种子和模式批量运行整机流程，检查故障下是否避免成功完成、双指抬起和底盘碰撞，并对停车类故障检查移动距离。 |

## 两种导航怎样接入

1. **`classic`** 使用 `map_front`、`map_left`、`map_rear`、`map_right` 更新 [`navigation.GridMap`](../navigation/__init__.py)。固定工位演示先跟踪预设 A 台航点，运输时用 `GridMap.plan()` 做 A\*，规划到 B 台预停靠点后再低速到站。探索和传统文本任务沿已观测的可通行区域行驶，复用 `explore._follow_route()`。`sim/navigation.py` 负责跟踪目标、保护并下发速度，与 `sim/` 同级的 `navigation/` 负责地图与路径搜索。
2. **`visual`** 使用前视深度和底盘坐标系下的相对目标，由 [`visual_nav.policy.Policy.command()`](../visual_nav/policy.py) 输出候选速度。固定工位演示默认用 `depth_policy.txt`，文本任务用 `local_goal_policy.txt` 跟踪搜索和停靠时的局部目标。两种视觉流程均直接使用深度和相对目标运行，省去运行时的栅格建图和 A\*。导航策略训练也复用仿真里的 `Robot` 和前视相机。见 [视觉导航说明](../visual_nav/README.md)。
3. **共用执行链**为「候选速度 → 模拟雷达扫掠检查 → 左右轮速度 → MuJoCo 物理步进」。雷达的职责是决定是否放行候选速度。取放时，工位 RGB-D 经 [`vision.detect()`](../vision/__init__.py) 分割蓝盒，再转成 `base_link` 下的机械臂目标。两种导航共用这套抓取和物理评分逻辑。

`sim.demo` 要求双指抬起、携带到 B 台、最终在托盘上静置，且无底盘碰撞采样。文本任务以双指抬起和最终在托盘上静置作为放置验收，报告仍包含携带和碰撞采样字段。

## 启动和查看结果

在 `dual_navigation/` 下按 [项目首页](../README.md#运行整机仿真) 创建 `.venv` 并安装仿真依赖，然后用以下命令运行。

```sh
mkdir -p artifacts/runs
MUJOCO_GL=egl .venv/bin/python -m sim.demo --navigation classic \
  --record artifacts/runs/sample.npz --map artifacts/runs/room \
  --report artifacts/runs/classic.json
MUJOCO_GL=egl .venv/bin/python -m sim.task --navigation visual \
  --task '把蓝盒放进托盘' --report artifacts/runs/text-task.json
MUJOCO_GL=egl .venv/bin/python -m sim.explore \
  --map artifacts/runs/explored --report artifacts/runs/exploration.json
MUJOCO_GL=egl .venv/bin/python -m sim.benchmark --navigation both --runs 12 \
  --report artifacts/runs/comparison.json
```

- 桌面环境可用 `MUJOCO_GL=glfw`，给 `sim.demo` 或 `sim.task` 加 `--viewer`。
- 给 `sim.demo` 加 `--fault obstacle` 或 `--fault stale_scan` 可检查停车保护。加 `--fault lost_camera` 或 `--fault invalid_depth` 可检查抓取感知失败。前视导航相机故障用 `--navigation visual --fault lost_nav_camera`。
- 演示和文本任务失败时，先看报告的 `stage` 和 `error`。在演示和探索报告中，`velocity_vetoes` 是速度被改写的控制采样数，`base_collision_samples` 是发现底盘接触的控制采样数。演示录制的 `.npz` 可交给 [`deploy.replay`](../deploy/README.md) 回放。

[跨模块代码导读](../docs/code-guide.md) · [架构和 ROS 接口](../docs/architecture.md) · [验收和排查](../docs/implementation.md)
