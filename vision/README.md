# 视觉：Python 训练、导出与推理

默认的 `local` 模型只识别 `blue box`：先用训练过的像素分类器分出蓝色区域，再用决策树筛选形状。它适用于本项目的受控工位；空画面、置信信号不足或多个候选会拒绝抓取。运行只需 NumPy。

```sh
MUJOCO_GL=egl .venv/bin/python -m vision.train --scenes 320 --views 2
.venv/bin/python -m vision.evaluate
```

MuJoCo 随机场景提供 RGB 和物体标注。按**场景**切分训练和留出集合，同一场景的不同视角不会同时出现在两边。导出为 `vision/tabletop.json`，留出回放为 `vision/held_out.npz`。训练也可用 `--output` 和 `--fixture` 写入其他位置。

## 可选：Meta SAM 3 和 SAM 3.1

在支持的独立 Python 环境按 [Meta 官方说明](https://github.com/facebookresearch/sam3) 安装模型代码、推理框架和 GPU 依赖。取得授权后下载与版本对应的权重，在项目内指定本地文件。模型与项目轻量模型从同一个接口读取 RGB。

```sh
export VISION_BACKEND=sam3
export VISION_SAM_CHECKPOINT="$PWD/weights/sam3.pt"
python -m deploy.replay artifacts/runs/sample.npz
```

SAM 3.1 使用官方 `sam3.1_multiplex.pt`，设置 `VISION_BACKEND=sam3.1`。任务停稳后按需取单帧；当前适配器在 3.1 的视频接口中提交一帧。装好依赖再测试授权模型的显存、P95 延时和真实工位准确率。缺少权重会报错，默认无网络下载。验收所用模型是随项目交付的轻量模型；Meta 权重及实跑结果不在包内。

ROS 运行时的推理在独立节点 `python3 -m vision.ros_node`，只负责分割、深度和 TF；C++ 客户端负责互锁与动作。
