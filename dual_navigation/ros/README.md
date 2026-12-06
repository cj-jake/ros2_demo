# ROS 2 Lyrical C++ 运行时

`ros/src/mobile_pick` 是独立的 colcon 源码包。`pick_mission` 编排取放，`base_guard` 保护底盘速度，`visual_driver` 提供视觉导航，三者均为 C++20 程序。`classic` 使用 Nav2，建图时接入 SLAM Toolbox；`visual` 使用深度策略。两种模式共用 MoveIt 2 和 UR 驱动接口。

## 构建与无硬件检查

从项目根目录运行。`prepare-ros` 将 apt 仓库包下载、校验并解包到项目内；`ros-env` 通过本地只读覆盖挂载验证环境，依赖主机的 ROS 2 Lyrical、`bubblewrap` 和启用的用户命名空间。

```sh
bash scripts/prepare-ros
bash scripts/ros-env colcon --log-base .runtime/colcon-log build \
  --base-paths ros/src --build-base .runtime/ros-build --install-base .runtime/ros-install
bash scripts/check-ros
bash scripts/check-planners
bash scripts/check-visual-ros
ROS_DOMAIN_ID=91 bash scripts/ros-env python3 -m ros.vision_smoke
```

`check-planners` 使用从仿真导出的地图、替代 `/camera_scan` 的录制扫描和固定 TF 来检查 Nav2 规划，
并在测试 `/scan` 上注入障碍，检查 Collision Monitor 的停车输出。该测试不启动深度投影或现场定位。
MoveIt 使用 UR Mock，只请求轨迹。`vision_smoke` 使用带 TF 的 RGB-D 测试帧验证视觉服务。
`check-visual-ros` 在同一个视觉目标下切换无雷达、无遮挡、雷达障碍，
验证 C++ 策略仍输出候选速度，而保护层只在无遮挡且数据新鲜时放行。

安装部署包到目标 Ubuntu 26.04 主机时，可用系统 ROS 包代替上述本地覆盖：
加载 `/opt/ros/lyrical/setup.bash`，在解包目录运行
`rosdep install --from-paths ros/src --ignore-src -y` 和 `colcon build --base-paths ros/src`，
然后加载该工作区的 `install/setup.bash`。

```sh
ros2 launch mobile_pick bringup.launch.py mode:=check
ros2 launch mobile_pick bringup.launch.py mode:=mock
ros2 launch mobile_pick bringup.launch.py mode:=check navigation:=visual
```

`check` 检查项目运行时，封锁整机任务执行；`mock` 另启动 UR 虚拟驱动和 MoveIt，不连接设备。两种模式的保护层输出都发到 `/preview/cmd_vel`。经典导航用 `ros/configure_nav2.py <输出.yaml>` 生成参数。经典导航的障碍层、SLAM 和 AMCL 吃的是 `/camera_scan`，它由深度相机投影而来；实体雷达的 `/scan` 只供停车。把地图传给 `map:=`，或用 `slam:=true` 建图；两种情况均传 `nav2_params:=`。视觉模式禁止传地图参数，使用前视深度和 `/odom`。

## 真机接口

| 接口 | 提供方或用途 |
|---|---|
| `/scan` | 实体雷达，只供停车。配置必须包含实测 `lidar_frame`、`lidar_xy_yaw` 和底盘保护尺寸；雷达需近 360° 平面覆盖。 |
| `/odom`、`odom → base_footprint` | 差速底盘的位姿、速度和时间戳反馈 |
| `/drive_camera/depth/image_rect_raw` | 前视导航深度；经典模式投影到 `/camera_scan`，视觉模式直接输入策略 |
| `/hardware/enabled` | 真机驱动或安全控制器定期发布当前允许状态，至少 10 Hz；失效后节点禁止动作 |
| `/hardware/cmd_vel` | `base_guard` 输出给底盘；底盘自身还须具备命令超时停车 |
| `/cmd_vel` | 进入 `base_guard` 的速度：来自经典的 Nav2 Collision Monitor 或视觉策略的候选动作；底盘驱动只订阅保护层输出 |
| `/joint_states` | UR 实测六轴状态；用校准的 `stow_rad` 判定可运输姿态 |
| `/robotiq_gripper_controller/gripper_cmd` | Robotiq 的 `ParallelGripperCommand` action，需单独启动适配器 |
| RGB-D、`camera_info`、光学系到 `base_link` 的 TF | 相机发布已配准深度，`vision.ros_node` 按时间戳做投影 |
| `/mission/start`、`/mission/cancel` | C++ 任务入口；启动即调用会被拒绝，须显式触发且互锁成立 |

机械臂参考 [UR ROS 2 Driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/tree/lyrical)，
夹爪参考 [Robotiq ROS 2 Driver](https://github.com/robotiq/robotiq-ros)，
相机可用 Lyrical 的 `realsense2_camera`，雷达可用能输出标准 `LaserScan` 的驱动。
底盘型号待定；驱动须对接上述三个底盘接口。发布包内的 Mock 节点用于测试这些接口。

以 `config/robot.example.yaml` 为起点填实际 A/B 工位、台面、夹爪和收臂参数。
将 `base_footprint` 到 UR 描述根坐标系的变换配置为实际安装关系，再在相同 ROS 域启动视觉服务。确认驱动和标定后，可用：

```sh
robot-vision
ros2 launch mobile_pick bringup.launch.py mode:=hardware robot_ip:=实际地址 \
  robot_config:=实际配置.yaml navigation:=classic map:=现场地图.yaml nav2_params:=现场导航.yaml
ros2 launch mobile_pick bringup.launch.py mode:=hardware robot_ip:=实际地址 \
  robot_config:=视觉工位配置.yaml navigation:=visual
```

模板的 `enable_motion` 为 `false`。在模拟验收之外，实际设备要完成驱动联调、工位测量以及制动和抓取验证。MoveIt 中的台面碰撞体目前是标定的固定工位几何；实机端会报告轨迹完成，独立的物体落盘确认仅由 MuJoCo 验收提供。软件互锁不能替代独立硬件急停。
