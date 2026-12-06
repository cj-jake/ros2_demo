# 验收结果与排查

本页区分 MuJoCo 整机仿真、ROS 软件接口检查和部署包离线回放。命令从 `dual_navigation/` 执行，环境安装见[项目首页](../README.md)。

## 1. 跑通一次取放与回放

```sh
mkdir -p artifacts/runs
MUJOCO_GL=egl .venv/bin/python -m sim.demo --navigation classic --seed 1 \
  --map artifacts/runs/room --record artifacts/runs/sample.npz --report artifacts/runs/classic.json
MUJOCO_GL=egl .venv/bin/python -m sim.demo --navigation visual --seed 1 \
  --report artifacts/runs/visual.json
.venv/bin/python -m deploy.replay artifacts/runs/sample.npz
```

两次演示成功时都应出现 `docked_A → detected → lifted → stowed_for_transport → docked_B → released_and_stowed`。`classic` 在运送前额外记录 `route_planned` 和路径点，`visual` 的 `policy_steps` 记录策略调用次数。正常任务期望 `success: true`；能生成报告的任务失败时，命令返回非零退出码，并在 `stage` 和 `error` 留下失败阶段和原因。`visual` 不接受 `--map`。

## 2. 已有报告怎么读

[`comparison.json`](../artifacts/runs/comparison.json) 的两组试验使用同一室内布局和相同的 12 个蓝盒初始位置种子，对比的是从出发到放置结束的整机任务。

| 指标 | `classic` | `visual` |
|---|---:|---:|
| 正常取放成功 | 12 / 12 | 12 / 12 |
| 行驶中的底盘环境接触采样 | 0 | 0 |
| 平均任务仿真时间 | 41.20 秒 | 31.45 秒 |
| 平均底盘行驶距离 | 3.68 米 | 3.37 米 |
| 故障验收 | 通过 | 通过 |

成功要求任务无错误、行驶中未记录底盘环境接触、盒子被双指抬起并运到 B 台，最后静置在托盘。时间是 MuJoCo 时钟，包含机械臂动作；这组数据只反映该仿真任务，未覆盖陌生场地或真实底盘。

- **导航模型**：[训练报告](../visual_nav/training.json) 包含 3,400 帧训练样本与 680 帧留出样本。`0.04054 m/s` 和 `0.35907 rad/s` 是预测速度相对示范动作的平均绝对误差，不能用于衡量到站位置精度。
- **蓝盒模型**：[`vision.evaluate`](../vision/evaluate.py) 用留出场景检查掩码 IoU（预测与标注掩码的交并比）、像素精确率、像素召回率和负例拒绝率。已有取放结果来自项目自带模型；SAM 是可选后端。

### 故障注入

在单次演示命令追加 `--fault <名称>` 即可复现。故障验收期望任务失败、没有抬起蓝盒、无底盘环境接触。

| 参数 | 注入场景 | 判定依据 |
|---|---|---|
| `stale_scan` | 停止刷新模拟雷达 | 保护层拦截候选速度，且行驶距离小于 `0.04 m`。 |
| `obstacle` | 在起点前放入障碍 | 同样要求有 `velocity_vetoes`，且行驶距离小于 `0.04 m`；由此确认确实发生了速度拦截。 |
| `lost_nav_camera` | 前视导航相机失效，仅用于 `visual` | 停在导航阶段，行驶距离小于 `0.04 m`；无传统导航回退。 |
| `lost_camera` / `invalid_depth` | 模拟工位识别无结果或深度无效 | 底盘可以先到 A 台，取放在感知阶段退出。 |

## 3. 各项验证覆盖什么

| 验证入口 | 覆盖范围 |
|---|---|
| 首页的 Python 回归测试 | 栅格寻路及导出、传感器与分割输入、双导航仿真、雷达保护和离线解包回放。 |
| [`sim.benchmark`](../sim/benchmark.py)（命令见[首页](../README.md#运行整机仿真)） | 用相同种子复跑两条路线，并记录故障、接触采样和速度拦截。两种模式都达到 90% 正常成功率且通过各自的故障检查时返回 0；要确认 12/12 需查看报告。 |
| ROS 工作区的 C++ 单元测试 | 检查运动互锁的判定、C++ 权重加载与视觉策略推理。 |
| [`scripts/check-planners`](../scripts/check-planners) | Nav2 在相机生成的示例地图上计算路径，测试用录制扫描替代 `/camera_scan`，并提供固定 TF；未验证 ROS 深度投影、SLAM 或 AMCL。MoveIt 配合 UR Mock 仅请求轨迹规划；障碍只注入测试 `/scan`，用于检查 Collision Monitor。 |
| [`scripts/check-ros`](../scripts/check-ros)、[`scripts/check-visual-ros`](../scripts/check-visual-ros) | 检查速度上限、障碍停车、扫描失效和收臂互锁；视觉测试对照 `/cmd_vel` 与 `/preview/cmd_vel`，确认没有雷达时策略仍可推理，保护层会阻止运动。 |
| [`ros.vision_smoke`](../ros/vision_smoke.py) | 使用合成 RGB-D 与 TF 检查取放视觉服务及 `base_link` 目标点。 |
| [部署包离线验收](../deploy/README.md) | 用 `SHA256SUMS` 核对文件；`robot-replay` 验证模型加载与坐标转换，`robot-verify-mock` 验证软件替身的故障逻辑。 |

ROS 构建和无硬件检查命令见 [ROS 说明](../ros/README.md#构建与无硬件检查)。目前尚未进行真机联调，实际相机和雷达标定、里程计漂移、制动距离以及夹爪取放效果均需现场测量。ROS 任务日志可报告轨迹执行结束，独立的盒子落盘评分仅由 MuJoCo 提供。

## 4. 根据现象定位问题

| 现象 | 先查哪里 |
|---|---|
| `route_planned` 缺失 | 先看 `navigation`。`visual` 本来就没有此事件；`classic` 先看是否完成 `stowed_for_transport`，再查相机地图和 [`GridMap.plan()`](../navigation/__init__.py)。 |
| 视觉模式一直没走 | 仿真看 `stage`、`error`、`policy_steps`。ROS 侧如果 `/cmd_vel` 没有候选速度，查前视深度、`/odom` 时间戳、目标坐标系和 [`VisualDriver::tick()`](../ros/src/mobile_pick/src/visual_driver.cpp)。 |
| 有候选速度，但保护层输出是零 | 查实体 `/scan` 是否新鲜、雷达安装坐标、障碍是否进入扫掠区，以及收臂、驱动许可和任务行驶许可。`check/mock` 看 `/preview/cmd_vel`，`hardware` 看 `/hardware/cmd_vel`。 |
| 传统 ROS 不出地图或路径 | 确认深度、相机内参、TF 与 `/camera_scan`，核对 `nav2_params`；建图用 `slam:=true`，已有地图时检查 `map` 路径和初始定位。实体 `/scan` 只供停车保护。 |
| 停到 A 台后没抓 | 检查蓝盒是否唯一、掩码有效深度是否足够、投影点是否在台面范围。ROS 侧看 `/vision/capture`、`/vision/target`，然后查机械臂与夹爪的执行反馈。 |
| 找不到模型 | 视觉导航查默认 `visual_nav/depth_policy.txt` 或 `--policy`（仿真）／`visual_checkpoint`（ROS）；工位分割的仿真 `--model` 是另一份配置。 |

[返回项目首页](../README.md) · [整体架构](architecture.md) · [代码导读](code-guide.md)
