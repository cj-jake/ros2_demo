# 系统架构与技术路线

项目演示一台室内移动机械臂：**从起点开到 A 台，抓取蓝盒，收臂运到 B 台，放入托盘**。有两条可切换的**底盘**导航路线，机械臂、取放视觉和最终的运动保护共用。本页说明组件怎么连接；查源码从[代码导读](code-guide.md)开始。

## 1. 先分清五层

```text
任务层：去 A 台 → 识别蓝盒 → 抓取并收臂 → 去 B 台 → 放置
  │
  ├─ 到站阶段
  │    工位目标、前视深度、底盘姿态 → 底盘导航层 → 候选速度
  │    候选速度、实体雷达、收臂状态 → 底盘保护层 → 车轮速度
  │
  └─ 取放阶段
       工位 RGB-D → 抓取感知层 → 蓝盒三维目标
       蓝盒目标（抓取）或工位标定点（放置）→ 机械臂执行层 → 机械臂／夹爪
```

| 技术 | 在这个项目里负责什么 |
|---|---|
| MuJoCo、MJCF | 模拟差速底盘、UR5e、Robotiq 两指夹爪、传感器、工位与接触。仿真入口是 `sim.demo`。 |
| Python、NumPy | 编写仿真任务、几何计算、模型训练、评估和离线回放。桌面目标识别也运行在 Python。 |
| 占据栅格、A\* | 传统**仿真**路线：深度观测更新二维栅格，A\* 在栅格上找路，自写跟踪器把路径点转成速度。 |
| ROS 2 Lyrical、C++20 | 部署运行时：`pick_mission` 编排动作，`visual_driver` 推理，`base_guard` 保护速度输出。 |
| Nav2、SLAM Toolbox、AMCL | 传统 **ROS** 路线：建图时用 SLAM Toolbox；使用一张已有地图时由 AMCL 定位；Nav2 规划和跟踪路径。它们的环境观测来自相机生成的 `/camera_scan`。 |
| MoveIt 2、UR 驱动 | ROS 端按给定目标和已配置的碰撞场景规划和执行机械臂轨迹，夹爪通过独立控制 action 接入。MuJoCo 演示则用项目的逆运动学和物理执行器。 |
| 本地蓝盒模型、SAM 3 / 3.1 | **取放**感知的替代后端，输出像素掩码。模型通过业务接口选择；不负责底盘导航。 |

## 2. 两套底盘导航

### `classic`：先建二维地图，再规划路径

**MuJoCo**：从起点跟踪预设 A 台坐标，同时在车上前、左、后、右四个方向渲染深度。从深度图中线取得平面距离，用相机的位置和朝向投影进地图：射线上经过的格子积累空闲证据，命中的格子积累障碍证据。取物并收臂后，A\* 从底盘位置规划到 B 台预停靠点，其间按底盘半径膨胀障碍，最终走一段直线进站。示例允许 A\* 搜索未观测格子，仍由保护层检查每段速度。报告中这条路线有 `route_planned` 事件，可查看路径点。

**ROS 2**：前视深度经 `depthimage_to_laserscan` 投影为 `/camera_scan`。虽然消息格式叫 `LaserScan`，这里的测量来自**相机**。[`ros/configure_nav2.py`](../ros/configure_nav2.py) 把 AMCL、SLAM Toolbox 和 Nav2 的代价地图观测配置到该话题。任务送出 `map` 坐标下的目标，Nav2 负责规划和跟踪。项目参数脚本保留基础配置里的规划器和控制器选型，所以不能把仿真里的 A\* 当作 ROS 端的算法选型。

### `visual`：从前视深度和目标直接得到候选速度

**训练**：`visual_nav/train.py` 在 MuJoCo 中改变柱子位置，生成带动作标签的示范。示范器知道训练布局，用 A\* 路线生成应当转向、前进或减速的标签。它只在离线训练时使用。

**推理**：

```text
前视深度（米）→ 采样 27 个像素距离 ─┐
                                    ├→ 33 个输入 → 64 单元隐藏层 → 候选 (v, ω)
里程计 + 工位目标 → 6 个目标特征 ────┘
```

`v` 是前进线速度（米/秒），`ω` 是绕竖轴角速度（弧度/秒）。相对目标包含底盘坐标下的前向、左向距离与朝向误差，再编码成六个特征。项目权重在 [`visual_nav/depth_policy.txt`](../visual_nav/depth_policy.txt)，仿真由 `Policy.load()` 读取，ROS 工作区将同一文件安装到包的 `config/`，由 C++ `DepthPolicy` 构造函数读取。两端的 `command()` 负责推理。到达工位附近时，执行阶段还会检查到站条件并做原地朝向对准。

这条路线在 ROS 启动时不带地图，也不启动 Nav2 规划器、SLAM 或 AMCL；工位目标配置在 `odom` 坐标。MuJoCo 提供理想的底盘姿态，ROS 改用设备发布的 `/odom`，两者的漂移表现不能等同。**这里的“端到端”范围是底盘导航**，抓取执行层仍由两种模式共用。

### 实体雷达在哪里介入

| 数据／节点 | 传统模式 | 端到端模式 |
|---|---|---|
| 实体雷达 `/scan` | ROS 的 Collision Monitor 和 `base_guard` 检查速度是否应当限速或停车；不喂给地图或定位。 | `base_guard` 检查候选速度；`visual_driver` 不订阅实体雷达。 |
| 相机投影 `/camera_scan` | 给地图、定位和代价地图提供几何观测。 | 不使用。 |
| 仿真 `scan()` | `Drive.guarded_step()` 采样模拟雷达，用于速度保护；录制时另存一帧供回放。 | 复用同一保护函数和录制逻辑。 |

保护层估计短时间执行候选速度时底盘会扫过的区域。障碍进入保护区、雷达超时、驱动许可失效或机械臂未收回时，最终速度为零。它不会提供新的绕行路线，也不会把视觉模式切回传统导航。2D 雷达只覆盖其扫描平面，实机保护范围由安装、制动距离和硬件急停共同决定。

## 3. 两个视觉模型分别做什么

| 项目 | 前视导航模型 | 工位蓝盒模型 |
|---|---|---|
| 什么时候调用 | `visual` 模式的底盘控制循环 | A 台停稳后 |
| 输入 | 前视深度和相对目标 | 工位 RGB 和目标短语 |
| 输出 | 候选 `(v, ω)` | 目标像素掩码；再由深度和标定算出三维点 |
| 权重和代码 | `visual_nav/depth_policy.txt`、`visual_nav/policy.py`、C++ `depth_policy.hpp` | `vision/tabletop.json` 或授权的 SAM 权重；`vision.detect()` |
| 怎么训练／评估 | 以示范动作监督学习；用留出布局检查动作误差，用整机仿真看是否到站 | 从仿真生成标注；像素分类器加区域形状分类，按场景切分评估 |

工位视觉从掩码中读取深度像素。已配准像素 `(u, v)` 的光学系三维坐标为 `((u-cx)z/fx, (v-cy)z/fy, z)`；再用外参或 TF 转到 `base_link`。接下来估计盒子顶面和中心，将目标交给逆运动学或 MoveIt。底盘未停稳之前不执行机械臂动作，机械臂收臂之前不允许底盘运输。

## 4. ROS 接口怎么串起来

| 接口 | 数据方向与职责 |
|---|---|
| `/mission/start`、`/mission/cancel` | 任务请求 → `pick_mission`。启动服务返回的是**是否接受任务**，任务结果看运行日志。 |
| `/navigate_to_pose` | `pick_mission` → 当前模式的导航 action；`classic` 使用 `map` 目标，`visual` 使用 `odom` 目标。 |
| `/drive_camera/depth/image_rect_raw`、`/odom` | 设备反馈 → 视觉策略。传统 ROS 路线另使用前视相机内参以生成 `/camera_scan`。 |
| `/vision/capture`、`/vision/target` | 任务请求一次抓取感知；工位视觉用 `PointStamped` 传回带时间戳的 `base_link` 目标点。 |
| `/move_action`、`/apply_planning_scene` | 任务更新工位和载荷碰撞体，交给 MoveIt 规划、执行机械臂。 |
| `/robotiq_gripper_controller/gripper_cmd` | 任务向夹爪发送开合动作，并检查驱动反馈。 |
| `/cmd_vel` → `/hardware/cmd_vel` | `classic` 的 `/cmd_vel` 来自 Collision Monitor，`visual` 的来自 `visual_driver`。`base_guard` 再判断是否放行；`hardware` 输出到 `/hardware/cmd_vel`，`check/mock` 输出到 `/preview/cmd_vel`。 |
| `/scan`、`/hardware/enabled`、`/joint_states`、`/mission/drive_enable` | 保护层检查实体雷达、驱动许可、机械臂收臂和任务行驶许可。 |

坐标约定：`map` 是传统路线的地图系，`odom` 是设备里程计系；底盘速度以 `base_footprint` 为参考，取放目标使用机械臂配置中的 `base_link`。实际的底盘到机械臂安装变换、相机外参、雷达安装偏置都需要现场标定。

下一步：[按任务跟读关键函数](code-guide.md) · [查看可复现验收](implementation.md) · [查看 ROS 构建与配置](../ros/README.md)。
