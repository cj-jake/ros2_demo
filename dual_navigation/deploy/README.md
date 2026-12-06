# 部署和离线验收

这个发布包的离线入口不需要 MuJoCo、ROS 或真机。Ubuntu 26.04 上安装
`python3-venv python3-numpy python3-setuptools python3-wheel` 后解包：

```sh
sh install.sh "$PWD/runtime"
runtime/bin/robot-replay sample.npz
runtime/bin/robot-verify-mock
```

`robot-replay` 读取同步的 `rgb`、`depth`、内参 `[fx,fy,cx,cy]`、光学系到
底盘的刚体变换，及同一帧的雷达扫描。输出目标三维点；它不执行机器人动作。
`robot-verify-mock` 测试传感器掉线、急停、运动冲突等情况，执行器为软件替身。
`SHA256SUMS` 用于验证包内文件：`sha256sum -c SHA256SUMS`。
`visual_nav/depth_policy.txt` 是端到端前视导航模型，和蓝盒识别权重分别加载。
若有 `example_map/`，它是仿真相机所建示例地图，只用于软件验证。

实时 C++ ROS 2 入口及硬件接线见项目的 `ros/README.md`（解包后位于发布包根目录下的 `ros/`）。实际机器人
需要自己的底盘、夹爪、雷达和相机驱动、标定与硬件急停反馈。
`calibration.example.json` 是回放标定字段示例；运动入口使用 ROS 的
`robot.example.yaml` 及实际发布的 TF。

如果压缩包有 `ros-prefix/`，它还包含 Ubuntu 26.04 x86-64 的 C++ 编译产物。
安装这台机器的 Lyrical 运行依赖后，可以用：

```sh
source /opt/ros/lyrical/setup.bash
source "$PWD/ros-prefix/share/mobile_pick/package.bash"
ros2 launch mobile_pick bringup.launch.py mode:=check
ros2 launch mobile_pick bringup.launch.py mode:=check navigation:=visual
```
