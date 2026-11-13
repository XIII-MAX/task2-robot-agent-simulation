# 自动尺度与共用几何（2026-11-13）

用户反馈新版仍穿模、要求避免每次人工确定尺寸，随后选择“局部网格同时用于显示和碰撞，外围保留高斯”，并授权使用已配置的DeepSeek服务测试。

## 根因与修复

旧版只验证不可见人工平面和测试墙。按旧倍率30，立体观测显示G1一处道路约高出平面0.37米，G2路线还进入车辆占据的位置。旧测试通过不能说明视觉环境没有穿模。

当前活动区域只有一份可见且可碰撞的局部Mesh，对其范围移除重叠高斯的3σ支持；外围保留NuRec。先从归一化RGB虚拟双目提取表面，再分别拟合路面，使用每个视图0.2米观测支持范围内的有界模型。稠密视差直接网格化会产生尖刺，所以未把建筑和植被的噪声高度整体作为活动Mesh；最终只替换已验证道路附近的小区域。它是近似局部重建，不是完整建筑Mesh。

地图分辨率0.1米，轮式导航中心净空0.55米，A*避开障碍和未知区域。无人机使用较小机体净空。路径由真实轮关节/推力控制执行；机器人尺寸不随环境缩放。启动前要求共用Mesh配套移除高斯，运行时逐帧检查机器人底部相对可见Mesh的高度和无人机净空。失败立即留下failure.json，不将任务完成文本当作成功证据。

## 一次准备，后续缓存

服务器项目目录：`/home/dataset-assist-0/task2-real-demo`。

```bash
/home/batchcom/miniconda3/envs/env_isaaclab/bin/python \
  -m tools_v8.prepare_auto_scene \
  --seed-config /home/dataset-assist-0/datasets/derived/scene001_c_local/scene001_demo.json \
  --source-ply /home/dataset-assist-0/datasets/incoming/ply_scenes/scene_001/scene_001_citygaussian.ply \
  --output /home/dataset-assist-0/datasets/derived/scene001_automatic
```

第一次自动采集、估计尺度、生成网格与路线并分离高斯。相同资产、活动区域、算法和权重直接命中缓存，不重新询问倍率。当前结果路径在输出目录的`scene_index.json`中；复用测试约1.16秒。源PLY内容SHA256、归一化坐标/区域、算法和权重哈希共同决定缓存键，发生变化时重新生成。

seed-config只提供现有资产的朝向和区域入口。采集会归一化缩放为1，旧倍率30不会作为尺度测量值使用。此版本针对给定活动区域自动准备，不宣称已在任意新PLY中自动发现所有活动区域、恢复所有朝向。

至少需要三个独立车辆参照；严重遮挡/三维覆盖不足的候选被剔除，同一车的多次检测不重复计数。不足时自动流程报错，不静默换用默认倍率。`--reuse-capture`可导入同一未修改资产、同一坐标系下已有的采集视图。

## 估计值与真实尺度

当前3个车辆参照基于4.5米类别长度先验，估计倍率约38.32，不确定范围约27.39～49.25。该范围来自类别先验和目标间离散度，不是统计覆盖率已标定的置信区间，`metric_calibrated=false`。它避免反复目测选倍率，但不能从没有米制证据的单份3DGS中创造精确真实尺度。以后取得控制点、带尺度轨迹或可靠深度，应优先替代类别先验。

识别工具在持久化隔离目录`/home/dataset-assist-0/runtime/scene-tools`，没有替换Isaac原有依赖。来源：[Ultralytics分割](https://docs.ultralytics.com/tasks/segment/)、[航拍OBB](https://docs.ultralytics.com/tasks/obb/)、[官方YOLO11权重](https://github.com/ultralytics/assets/releases/tag/v8.3.0)。

## 真实模型与验证证据

私有配置仍为`config/llm.local.json`，未输出或改写用户密钥。通过用户配置的网关做过一次小预算真实stop调用，得到工具调用和服务响应编号，记录于`runs/deepseek_tool_probe_01`。

第一轮真实模型任务`runs/automatic_deepseek_live_01`：任务完成、model_live_verified=true、四Agent各8次模型调用，共32次；3840个机器人帧的穿透检查失败为0，地面接地偏差约−1.46～+1.46厘米。任务有被拒绝或失败的导航尝试，不能描述为全部动作成功。

随后依据日志修复工具契约：地面模型schema只接受XY，无人机使用XYZ，向模型提供可达航点；导航不支持的终点与控制器故障分别反馈；停止后不因epoch变化单独反复调用模型。局部斜面上的位置保持从出生起采用更小容差，避免等待推理时沿坡漂出窄导航区。

第二轮`runs/automatic_deepseek_live_02`：completed=true、model_live_verified=true，四台实际位移分别约1.878/1.599/1.598/1.572米，26次真实模型调用，0次工具拒绝/失败、0次Agent决策错误。检查2904个机器人帧，0次穿透阈值失败，接地偏差约−1.45～+1.46厘米；仿真23.933秒。源记录保留模型回执与实际动作的绑定。

本地与服务器最终回归59项。视频按原始相机宽高比放入画面，避免将4:3原始帧拉伸成16:9而改变机器人观感。局部Mesh与高斯背景目前仍有明显接缝，视觉精修和完整场景表面重建尚未完成；本轮不把这些描述为已解决。

新视频`D:\Dsh\works\scene001_automatic_deepseek.mp4`：1920×1080、30fps、23.933秒，359张实际仿真采样帧，非合成机器人轨迹。SHA256为`AA33EC8DD66A29E5397E828938A8F39EC745ABD4C90E4982CACA2B56AD819B76`。第二轮最终记录10个技能动作全部成功，服务报告合计166766 tokens（prompt159298、completion7468）；未推算供应商收费。

日常真实模型运行不需要复制缓存哈希或再次确定尺寸：

```bash
/home/batchcom/miniconda3/envs/env_isaaclab/bin/python \
  -m tools_v8.launch_demo \
  --scene-index /home/dataset-assist-0/datasets/derived/scene001_automatic/scene_index.json \
  --llm-config config/llm.local.json --mode live --seconds 120 \
  --output runs/my_next_live_run
```
