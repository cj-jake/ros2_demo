# 双方案室内移动机械臂

这是独立的 Ubuntu 26.04 / ROS 2 Lyrical 项目根目录。两套导航共用 MuJoCo 场景、UR5e、夹爪、取放任务和雷达停车链路，运行时显式选择。模型、训练、测试和部署脚本都在此目录，不引用上一层项目。

| 模式 | 决定怎么走 | 激光雷达 |
|---|---|---|
| `classic` | 相机深度构建占据栅格；MuJoCo 用 A*，ROS 启动经典 Nav2。 | 独立拦截速度。 |
| `visual` | 前视深度图、基于自身姿态的相对工位目标 → 训练得到的网络 → 候选线速度和角速度。 | 独立拦截速度；不参与推理、定位或寻路。 |

两种模式都可以由激光雷达判定停车；没有雷达数据、数据过期或预测底盘扫掠范围被占用时，保护层输出零速度。视觉模式不会自动切回传统规划。相机掉线时视觉模式停止；到达工位最后几厘米后，会原地低速对准工位朝向。

## 文档导览

1. [整体架构与技术路线](docs/architecture.md)：看两套导航的区别、从传感器到执行器的数据流，以及实体雷达的保护边界。
2. [代码导读与关键函数](docs/code-guide.md)：跟着一次 A 台抓取、B 台放置的任务，从仿真和 ROS 入口追到建图、策略、抓取、互锁和部署。
3. [验收结果与排查](docs/implementation.md)：复现仿真和软件检查，解读报告，从故障现象定位到相关接口和源码。

## 运行整机仿真

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-sim.txt
mkdir -p artifacts/runs
MUJOCO_GL=egl .venv/bin/python -m sim.demo --seed 1 \
  --navigation classic \
  --record artifacts/runs/sample.npz --map artifacts/runs/room \
  --report artifacts/runs/classic.json
MUJOCO_GL=egl .venv/bin/python -m sim.demo --navigation visual --seed 1 \
  --report artifacts/runs/visual.json
MUJOCO_GL=egl .venv/bin/python -m sim.benchmark --navigation both --runs 12 \
  --report artifacts/runs/comparison.json
```

桌面环境可以用 `MUJOCO_GL=glfw .venv/bin/python -m sim.demo --navigation visual --viewer`
观看取放。加 `--fault obstacle` 可注入障碍，加 `--fault stale_scan` 可模拟雷达超时。

传统仿真首段驶向 A 台时采集多方向深度画面；A 到 B 用相机地图上的 A* 到预停靠点，再低速到站。视觉仿真全程用前视相机给出候选速度。两种仿真均使用模拟器提供的底盘姿态作为理想里程计，不能据此推断实机漂移表现。仿真另用物体真实位置和接触数据评分；这些数据不进入视觉模型。

仿真和训练工具用 Python。**部署端视觉导航推理、任务编排、底盘互锁均用 C++**。桌面目标分割依旧支持 Python 轻量模型或 Meta SAM，两个导航模式共用同一抓取流程。

## 训练与部署

```sh
MUJOCO_GL=egl .venv/bin/python -m vision.train
.venv/bin/python -m vision.evaluate
MUJOCO_GL=egl .venv/bin/python -m visual_nav.train --epochs 180
.venv/bin/python -m deploy.replay artifacts/runs/sample.npz
.venv/bin/python -m deploy.build_archive dist/dual-navigation-deploy.tar.gz \
  --recording artifacts/runs/sample.npz --map artifacts/runs/room
```

- [视觉与训练](vision/README.md)：标注生成、训练导出、留出回放、SAM 3/3.1。
- [前视导航训练与接口](visual_nav/README.md)：视觉模仿学习、模型输入输出和导出协议。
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
