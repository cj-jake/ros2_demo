# 端到端视觉底盘

`train.py` 从 MuJoCo 渲染前视深度图。离线示范器用已知场景几何生成候选路线，在两个任务方向上采样姿态、扰动和场景，监督网络输出 `(linear_x, angular_z)`。训练和评估按布局分开，主运行时只加载模型，不载入示范器或地图。

```sh
OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl .venv/bin/python -m visual_nav.train \
  --scenes 24 --samples 85 --epochs 180
```

`--dataset` 可选导出训练深度、目标、专家动作和场景 ID。已训练的 `depth_policy.txt` 是 C++ 和 Python 共用模型，`training.json` 保存留出布局的动作误差。前视深度默认 3:2、竖直视场 60°、水平朝前，ROS 部署前需核对实际相机安装参数。模型还接收相对于底盘的目标位姿；ROS 视觉模式的工位配置使用 `odom` 坐标，并假定工位间里程计漂移足够小。

独立雷达保护既不将距离传给策略，也不输出绕行路线。新场景、长距离里程计漂移及实机相机与地面材质的变化需要实机验证；当前模型是在模拟室内工位任务上训练的小模型。

## 文字任务的局部目标策略

`sim.task --navigation visual` 加载 `local_goal_policy.txt`。其动作示范来自随机场景视角和短距离相对目标，涵盖搜索、绕开障碍后继续行驶和接近工位。目标相对方位决定示范转向，前方深度余量约束示范速度；训练和评估使用不同的布局编号。重新生成权重：

```sh
OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl .venv/bin/python -m visual_nav.train_local
```
