# 室内移动机械臂：MuJoCo 仿真到 ROS 2 部署

Ubuntu 26.04 x86-64 项目。机器人先扫描走廊并到达 A 台，用 RGB-D 找到蓝盒；UR5e 和两指夹爪完成抓取、收臂运输，再到 B 台放置。MuJoCo 场景、模型文件、训练脚本、C++ ROS 软件及部署发布脚本都在本目录。

## 运行整机仿真

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-sim.txt
mkdir -p artifacts/runs
MUJOCO_GL=egl .venv/bin/python -m sim.demo --seed 1 \
  --record artifacts/runs/sample.npz --map artifacts/runs/room \
  --report artifacts/runs/demo.json
MUJOCO_GL=egl .venv/bin/python -m sim.benchmark --runs 50 \
  --report artifacts/runs/simulation.json
```

桌面环境可以用 `MUJOCO_GL=glfw .venv/bin/python -m sim.demo --viewer` 观看取放。

首段驶入 A 台时积累带姿态的激光扫描，生成占据栅格；A 到 B 使用膨胀地图上实时得到的 A* 路径。仿真用底盘仿真姿态作为扫描和导航输入，独立测试记录物体真实位置、双指接触、运输和落盘；后者不用于计算抓取目标。真实导航入口使用设备里程计、SLAM Toolbox、AMCL 和 Nav2。仿真底盘是带动力轮的物理模型，末端为带关节和接触的 Robotiq 模型。

仿真工具用 Python 便于演示和做批量实验；**真机运行的任务状态机、底盘互锁、ROS 2 action 编排用 C++**。模型训练、评估与可选的 Meta SAM 推理用 Python。

## 训练与部署

```sh
MUJOCO_GL=egl .venv/bin/python -m vision.train
.venv/bin/python -m vision.evaluate
.venv/bin/python -m deploy.replay artifacts/runs/sample.npz
.venv/bin/python -m deploy.build_archive dist/robot-deploy.tar.gz \
  --recording artifacts/runs/sample.npz
```

- [视觉与训练](vision/README.md)：标注生成、训练导出、留出回放、SAM 3/3.1。
- [ROS 2 C++ 构建和接线](ros/README.md)：真实系统、Mock 启动和测试。
- [部署包](deploy/README.md)：发布包内含源码、模型及校验、标定模板、启动参数和回放；可脱离 MuJoCo 使用。
- 构建 C++ 后，可给 `deploy.build_archive` 加上 `--compiled-prefix .runtime/ros-install/mobile_pick` 一并打包可执行文件。

回归测试：

```sh
.venv/bin/python -m pip install pytest
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 MUJOCO_GL=egl \
  .venv/bin/python -m pytest --basetemp=.runtime/pytest tests -q
```

模型许可证和上游原文件在 `sim/assets/`，来自 [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)。实机尚未进行硬件联调；设备驱动、标定和停止距离按现场配置。
