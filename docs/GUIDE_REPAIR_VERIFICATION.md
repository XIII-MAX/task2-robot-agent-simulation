# 指南修复结果（2026-11-13）

依据用户提供的《3DGS PLY 场景物理化与机器人尺度校正实施指南》执行已知问题修复；用户明确选择比例候选C。原始PLY、原资产和旧倍率5结果保留。

## 已完成与实际证据

| 项目 | 结果 |
|---|---|
| PLY诊断 | binary little-endian，4,000,000顶点，含opacity/scale/rot/SH字段，无face；确认3DGS，不是碰撞Mesh |
| 尺度配置 | `config/scene_alignment.json`固定Sim(3)，倍率30、Z-up、米制世界；metric_calibrated=false |
| 机器人尺度 | Carter/Crazyflie源几何不缩放，机器人位于场景变换之外；C候选相对旧版大小为1/6 |
| 局部碰撞 | 固定0.25米网格平整道路代理、可阻挡的人工测试墙、1.8米开口、0.45米动态箱子 |
| 飞行高度 | 相对局部地面0.4～6米；允许世界Z为负值；高度约束传给Agent |
| 进展判断 | 三维航点把垂直位移计入进展；规则策略到达检查包含高度 |
| 相机退化 | 自定义up与视线平行时选择正交辅助轴，拒绝零或非有限up |
| 完成判定 | 目标完成后等待现有动作/推理结束；有运行中动作不能直接宣告任务完成 |
| 模型配置 | 新JSON、默认profile、逐机器人覆盖、base_url、model、api_key/api_key_env、超时/重试/token预算，兼容旧profiles/env |
| 自动回归 | 本地与服务器50/50；包括配置驱动真实HTTP请求边界、凭据不进入日志、米制变换/高度/相机回归 |

## 实际Isaac物理验收

服务器目录：`/home/dataset-assist-0/task2-real-demo/runs/local_physics_c_01`。

- 地面机器人受地面稳定支撑，机器人底部与代理平面接触。
- 同一车道的机器人被测试墙挡住；另一台轮式机器人通过开口并到达目标。
- 轮式机器人真实接触推动动态箱子，水平位移约1.485米，未通过写位姿移动箱子。
- 无人机稳定到达相对地面3米的目标航点。
- 从代理上方3米做PhysX射线查询，命中距离3.00000048米。
- 输出`physics_acceptance.json`、四张实际仿真帧、`scene_collision.usda`、`scene_dynamic.usda`和`simulation.usda`。

此验收检查的是人工代理和轮式推动，不是机械臂抓取，也不是Agent自主协商清障任务。测试材质的摩擦系数是实验设定，尚未按真实道路和轮胎测量校准。

## C比例完整任务

服务器目录：`runs/scene001_c_rule_01`，监督启动器输出`ACCEPTED rule_fallback completed True`。

- 6/6动作成功，最终没有运行中动作，Agent决策错误0。
- 仿真12.2秒，任务循环墙钟25.265秒（不含Isaac启动）。
- 实际累计位移：G1 6.457米、G2 1.661米、U1/U2各6.044米。
- 本轮为rule_fallback，所有机器人模型调用均为0；未宣称DeepSeek/Kimi真实接通。

新视频：`D:\Dsh\works\scene001_physical_agents_c.mp4`，1920×1080、30fps、12.2秒，183张实际采样帧重复编码。SHA256：`C65C33843328D51020CB230B15D9F7D501659CF84DF5721A3AD774639FD0905B`。预览帧已人工检查；高斯近景本身模糊，人工代理与真实道路仍是近似贴合，不把当前画质当作已完成的高保真场景重建。

## 模型配置使用

开发机已创建权限600的`config/llm.local.json`无密钥模板，本地也有副本。修改所选profile的base_url、model和api_key，或填写api_key_env引用已有环境变量。详见`docs/LLM_CONFIG.md`。密钥文件被Git忽略，未写入补丁包、日志或manifest。

## 与指南各阶段的边界

P0诊断已完成；P1已统一坐标并采用用户选定的估计尺度，仍缺真实参考距离，不能算实测米制标定。P2已验证一小块人工物理实验区；其地面/墙体与真实建筑的精确贴合尚未测量，不代表完整场景Mesh。P3验证了轮式行驶、飞行、接触推动及PhysX代理查询；NuRec路面深度通道曾返回inf，不能声称高斯深度或LiDAR、SLAM已通过。P4保留多Agent独立上下文和受约束工具，但真实模型服务调用、感知发现/竞价清障/操作机器人协作仍待相应实现和凭据。P5完整场景与规模实验未在本次修复中宣称完成。

原近似采样地面生成入口用于历史复现与比例诊断；推荐入口已改为`prepare_scene --local-road --alignment config/scene_alignment.json`。所有新资产和日志写在持久卷，不修改原始PLY。
