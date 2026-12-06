# 代码导读：跟着一次搬运阅读项目

本页从运行入口往下看，每一节都回答「进来什么数据」「这一层做什么」「结果交给谁」。了解两种导航何时接入先看[架构](architecture.md)。

## 1. 工程目录和入口

```text
dual_navigation/
├── sim/                  MuJoCo 场景、底盘、感知、机械臂和任务评分
├── navigation/           传统仿真用的占据栅格与 A*（代码在 __init__.py）
├── visual_nav/           视觉底盘的训练、推理、权重和训练报告
├── vision/               工位识别、蓝盒权重、可选 SAM、ROS 视觉服务
├── ros/
│   ├── src/mobile_pick/  C++ 节点、ROS 启动文件、标定参数模板
│   └── *_smoke.py        用测试消息验证真实 ROS 节点的接口
├── deploy/               离线回放、校验、打包和安装脚本
├── scripts/              构建环境及一键 ROS 验证
├── tests/                Python 回归测试
└── artifacts/runs/       地图、传感器样本、演示和对比报告
```

| 想做什么 | 从哪里开始看 |
|---|---|
| 看一次完整取放 | `python -m sim.demo` → [`sim/demo.py`](../sim/demo.py) 的 `run()`、`perform()` |
| 看两种导航对比 | `python -m sim.benchmark` → [`sim/benchmark.py`](../sim/benchmark.py) |
| 看导航模型怎么学出来 | `python -m visual_nav.train` → [`visual_nav/train.py`](../visual_nav/train.py) |
| 看桌上物体怎么识别 | `python -m vision.train` → [`vision/train.py`](../vision/train.py)；运行取物看 `vision.detect()` |
| 看 ROS 启动和任务入口 | `ros2 launch mobile_pick bringup.launch.py` → [`bringup.launch.py`](../ros/src/mobile_pick/launch/bringup.launch.py) → [`mission.cpp`](../ros/src/mobile_pick/src/mission.cpp) |
| 只检查部署包和数据 | `python -m deploy.replay`、`python -m deploy.verify` → [`deploy/`](../deploy/README.md) |

Python 命令在项目根目录用该项目的 `.venv/bin/python` 运行，ROS 的构建和启动方法见 [ROS 说明](../ros/README.md)。

## 2. 从启动到驶入 A 台

| 关键函数 | 输入和作用 | 结果交给谁 |
|---|---|---|
| [`sim.demo.run()`](../sim/demo.py) | 读取 `navigation_mode`、随机种子、模型路径和故障参数，创建 `Robot`、渲染器；选择 `Drive` 或 `VisualDrive`。 | 把配置好的对象交给 `perform()`。 |
| [`sim.demo.perform()`](../sim/demo.py) | 用同一顺序执行到站、抓取、运输和放置，记录事件与故障。退出时把轮速归零。 | 返回 JSON 可序列化的任务报告。 |
| [`sim.robot.Robot.__init__()`](../sim/robot.py) | 加载 [`scene.xml`](../sim/scene.xml)，初始化关节与夹爪，按种子扰动蓝盒初始位置，求出运输姿态。 | 世界状态和执行器交给导航、感知和机械臂逻辑。 |
| [`Drive.waypoint()`](../sim/navigation.py) | 传统路线的单航点跟踪器。用位置与朝向误差生成候选速度；途中定期采深度更新地图。 | 候选速度交给 `guarded_step()`，不直接写车轮。 |
| [`VisualDrive.waypoint()`](../sim/navigation.py) | 视觉路线的航点入口。读取前视深度，用 [`body_goal()`](../visual_nav/geometry.py) 把工位目标转成底盘相对目标，调用视觉策略。 | 同样把候选速度交给 `guarded_step()`，循环直到到站或超时。 |
| [`Drive.guarded_step()` / `gate_velocity()`](../sim/navigation.py) | 取最近一帧模拟雷达扫描，检查可用性，预测短时速度下的底盘扫掠区域。 | 允许通过或把速度置零，然后 `Robot.wheels()` 换算左右轮目标，`advance()` 推进仿真。 |

## 3. 传统地图和视觉速度是怎么得到的

### 传统路线

1. [`observe_depth_map()`](../sim/sensors.py)：渲染四向深度，按各相机朝向，把中间行换成平面距离与角度。
2. [`GridMap.observe()`](../navigation/__init__.py)：输入观测时的二维姿态、距离、角度范围；逐帧累积空闲和障碍证据。`GridMap.occupancy()` 将内部证据变成 `-1`（未观测）、`0`（空闲）、`100`（占用）。
3. [`GridMap._blocked()` / `GridMap.plan()`](../navigation/__init__.py)：按半径扩展障碍和边界；A\* 搜索时禁止斜向切穿墙角，输出以米为单位的世界坐标路径点。
4. [`GridMap.save()` / `GridMap.load()`](../navigation/__init__.py)：写出或重新加载项目自己的 PGM/YAML 地图。图像存格子，YAML 存分辨率、世界原点、占用阈值等元数据。

如果要改传统路径怎么绕障碍，先读 `plan()`；如果路径正确但车跟不上，看 `Drive.waypoint()`；如果候选速度被门限清零，看 `gate_velocity()`。

### 视觉路线

1. [`course()` / `demonstrations()`](../visual_nav/train.py)：离线生成示范路径；渲染不同位置、姿态和布局下的深度画面，输出画面特征、目标和示范速度。
2. [`fit()`](../visual_nav/train.py)：最小化模型与示范动作间的误差。`main()` 按布局 ID 拆分训练和验证，导出权重，再重新加载导出的权重做评估。
3. [`features()` / `Policy.command()`](../visual_nav/policy.py)：校验深度和目标、构造输入、计算网络输出，最后限制速度范围。`Policy.save()` 和 `Policy.load()` 负责文本权重格式。
4. [`DepthPolicy::command()`](../ros/src/mobile_pick/src/depth_policy.hpp)：部署的 C++ 推理实现，读取同一权重格式。它的输入签名只有图像尺寸、深度数组和相对目标，没有地图或雷达。
5. [`VisualDriver::tick()`](../ros/src/mobile_pick/src/visual_driver.cpp)：检查深度和里程计时间戳，解码米或毫米深度，计算相对目标，回传导航反馈并发布候选速度。`finish()` 在到达、取消或失败时发送零速度并结束 action。

## 4. A 台抓取与 B 台放置

| 函数 | 作用 |
|---|---|
| [`camera_frame()`](../sim/sensors.py) | 渲染工位相机的 RGB 与对齐深度，给出像素内参和光学系到 `base_link` 的变换。录制时附带一帧雷达，供诊断回放。 |
| [`vision.detect()`](../vision/__init__.py) | 输入 RGB、目标短语和可选模型，输出与图像同高宽的布尔掩码。本地后端由 [`local.predict()`](../vision/local.py) 做像素分类与区域判别；授权的 SAM 后端由 [`sam.segment()`](../vision/sam.py) 适配。 |
| [`estimate_pick()`](../sim/sensors.py) | 将掩码内的有效深度反投影，过滤工位外点，从盒子顶面估计中心；深度点不足就退出抓取。 |
| [`Robot.ik()` / `move_joints()`](../sim/robot.py) | `ik()` 用阻尼雅可比迭代，把夹爪三维目标变成六个关节角；`move_joints()` 插值目标并推进仿真，`move()` 检查末端实际误差。 |
| [`Robot.grip()` / `pad_contacts()` / `stow()`](../sim/robot.py) | 开合夹爪、检查左右指垫接触、把机械臂收回到运输姿态。B 台的放置点已预设，不需要重新识别蓝盒。 |
| [`Evaluation.sample()` / `result()`](../sim/evaluation.py) | 独立评分：双指抬起、携带到 B 台、盒子最后静置在托盘。评分读取仿真接触和真值，不向决策层提供目标。 |

部署侧对应的视觉入口是 [`Capture.capture()` / `point()`](../vision/ros_node.py)：接收抓取请求、校验 RGB 与深度的时间和尺寸、查询相机 TF，再发布目标点。识别训练入口 [`vision.train.train()`](../vision/train.py) 从渲染标注中拟合像素分类器和区域树；[`vision.evaluate.evaluate()`](../vision/evaluate.py) 在留出数据上计算分割指标。

## 5. ROS 里的关键函数与仿真如何对应

| 文件／函数 | 对照仿真时怎么读 |
|---|---|
| [`bringup.setup()`](../ros/src/mobile_pick/launch/bringup.launch.py) | 类似 `sim.demo.run()` 的选路部分：启动任务和保护节点；`visual` 启动 `visual_driver`，`classic` 在传入地图或启用 SLAM 时启动 Nav2。`check/mock` 把保护输出重映射到预览话题。 |
| [`Mission::run()`](../ros/src/mobile_pick/src/mission.cpp) | 类似 `sim.demo.perform()`。同一份 C++ 任务逻辑根据配置向不同导航服务器送目标，抓取和放置顺序不变。 |
| [`Mission::navigate()` / `act()` / `wait()`](../ros/src/mobile_pick/src/mission.cpp) | 发送导航目标，等待 action 接受和完成，处理超时、取消及互锁失效；行驶期间发布行驶许可，到站检查底盘已经停稳。 |
| [`Mission::motion()` / `tool()` / `update_scene()` / `gripper()`](../ros/src/mobile_pick/src/mission.cpp) | 把工具位置、姿态、工位桌面、碰撞体和夹爪开合转换成 MoveIt 请求和夹爪动作。 |
| [`FeedbackReader::state()` / `permit()`](../ros/src/mobile_pick/src/feedback.hpp) | 汇总设备许可、雷达、里程计和关节反馈是否新鲜，以及底盘停稳、机械臂收臂等条件。`permit()` 定义在 [`guard.hpp`](../ros/src/mobile_pick/src/guard.hpp)。 |
| [`BaseGuard::clear()`](../ros/src/mobile_pick/src/base_guard.cpp) | 用安装标定把实体雷达点换到底盘坐标，检查有限时域内的扫掠矩形。速度处理定时器同时检查消息与互锁，并按模式发布限速结果或零速。 |

## 6. 报告、回放和部署文件

| 函数／文件 | 内容 |
|---|---|
| [`sim.benchmark.main()`](../sim/benchmark.py) | 对两种模式运行相同的蓝盒种子和共有故障；视觉模式另测前视相机失效。汇总成功率、保护动作及碰撞采样。 |
| [`deploy.replay.replay()`](../deploy/replay.py) | 读 `.npz`、校验数据形状与变换、跑桌面分割并输出三维点和雷达前方距离诊断。它是离线工具，不发 ROS 速度。 |
| [`deploy.guard.denial()`](../deploy/guard.py) / [`deploy.verify.verify()`](../deploy/verify.py) | 判定离线动作请求是否需要拒绝，并通过软件替身检查停机和互锁。ROS 在线速度保护由 C++ `base_guard` 执行。 |
| [`deploy.build_archive.build_archive()`](../deploy/build_archive.py) | 复制必要源码、导出模型和样本，写 SHA-256 校验清单；给定 `--compiled-prefix` 时也打包已经构建好的 C++ 节点。 |

### 回放数据和报告字段

- `sample.npz`：取物工位的 `rgb`（RGB8）、`depth`（米）、`intrinsics`（`fx, fy, cx, cy`）、`camera_to_base`（4×4 齐次矩阵）、`scan`（米）、`angle_min`、`angle_increment`（弧度）。**这不是底盘策略的训练数据**，导航训练数据由 `visual_nav.train --dataset` 单独导出。
- 演示报告：`stage` / `error` 是最后阶段和失败原因；`events` 记录阶段切换、底盘位姿和部分中间结果；`policy_steps` 是视觉策略调用次数，传统模式为 0。
- `velocity_vetoes` 是候选速度被保护层改写的**控制采样数**；`base_collision_samples` 是巡航中底盘与环境接触的**采样数**，都不是独立障碍或碰撞次数。
- `simulation_s` 是 MuJoCo 时钟，包含取放和收臂；`distance_m` 是逐步累计的底盘行驶距离。比较部署性能时需要另测实际速度、控制周期和硬件延迟。

[返回工程首页](../README.md) · [技术路线与接口](architecture.md) · [验收与排查](implementation.md)
