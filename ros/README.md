# ROS 2 Lyrical C++ 运行时

`ros/src/mobile_pick` 是独立的 colcon 源码包。`base_guard` 和 `pick_mission` 是 C++20 可执行程序，导航采用 Nav2，建图采用 SLAM Toolbox，机械臂轨迹采用 MoveIt 2 和 UR 厂商驱动。

## 构建与无硬件检查

从项目根目录运行。`prepare-ros` 将 apt 仓库包下载、校验并解包到项目内；`ros-env` 通过本地只读覆盖挂载验证环境，依赖主机的 ROS 2 Lyrical、`bubblewrap` 和启用的用户命名空间。

```sh
bash scripts/prepare-ros
bash scripts/ros-env colcon --log-base .runtime/colcon-log build \
  --base-paths ros/src --build-base .runtime/ros-build --install-base .runtime/ros-install
bash scripts/check-ros
bash scripts/check-planners
ROS_DOMAIN_ID=91 bash scripts/ros-env python3 -m ros.vision_smoke
```

`check-planners` 用 MuJoCo 捕获的扫描与地图分别调用 Nav2、MoveIt 的规划接口，
并检查注入的障碍会让 Collision Monitor 输出停车。MoveIt 使用 UR Mock，
测试只请求轨迹。`vision_smoke` 使用带 TF 的 RGB-D 测试帧验证视觉服务。

安装部署包到目标 Ubuntu 26.04 主机时，可用系统 ROS 包代替上述本地覆盖：
加载 `/opt/ros/lyrical/setup.bash`，在解包目录运行
`rosdep install --from-paths ros/src --ignore-src -y` 和 `colcon build --base-paths ros/src`，
然后加载该工作区的 `install/setup.bash`。

```sh
ros2 launch mobile_pick bringup.launch.py mode:=check
ros2 launch mobile_pick bringup.launch.py mode:=mock
```

`check` 检查项目运行时，封锁任务执行；`mock` 另启动 UR 虚拟驱动和 MoveIt，不连接设备。两种模式的底盘指令都发到 `/preview/cmd_vel`，和真机输出分开。`ros/configure_nav2.py <输出.yaml>` 从当前 Lyrical 安装生成参考参数，检查并按真实底盘脚印和制动距离调整。把地图传给 `map:=`，或用 `slam:=true` 建图；两种模式均传 `nav2_params:=`。操作员需要向 AMCL 提供初始位置，或在建图模式下用符合现场条件的受控遥控移动。

## 真机接口

| 接口 | 提供方或用途 |
|---|---|
| `/scan`、`/odom`、`odom → base_footprint` | 雷达与差速底盘；速度、位姿和时间戳必须来自设备反馈 |
| `/hardware/enabled` | 真机驱动或安全控制器定期发布当前允许状态，至少 10 Hz；失效后节点禁止动作 |
| `/hardware/cmd_vel` | `base_guard` 输出给底盘；底盘自身还须具备命令超时停车 |
| `/cmd_vel` | Nav2 Collision Monitor 的限速／停车输出，底盘驱动不要直接订阅 |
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
  robot_config:=实际配置.yaml map:=现场地图.yaml nav2_params:=现场导航.yaml
```

模板的 `enable_motion` 为 `false`。在模拟验收之外，实际设备要完成驱动联调、工位测量以及制动和抓取验证。MoveIt 中的台面碰撞体目前是标定的固定工位几何；实机端会报告轨迹完成，独立的物体落盘确认仅由 MuJoCo 验收提供。软件互锁不能替代独立硬件急停。
