# scene_002比例纠正与调研报告落实（2026-11-14）

本页取代上一版23.44倍率的比例结论。用户指出机器人比例严重失调，随后提供《3DGS PLY 物理化与尺度对齐——异构机器人仿真实施调研报告》。报告作为技术参考；保留用户要求的全场景和至少10台实体，不因报告中的局部2–3机器人起步建议退回旧规模。

## 根因与实际纠正

旧尺度23.4367来自跨场景度量深度先验校正，没有scene_002本场景的可靠尺寸验证。重新观察本场景树冠下乘用车，发现旧尺度将参考车辆压成约1.10米，而Carter实际包围盒长约0.672米，因此比例显著错误。Stage不是厘米误读：实际`metersPerUnit=1`、`upAxis=Z`，机器人根缩放始终是1。

修复还移除了车辆去重中固定的0.12源单位距离：scene_002的车辆长度仅约0.05源单位，固定距离会把不同汽车合并。现在按物体自身长度去重；相同车辆的重复视角先聚合，不能用重复帧数量压倒其他独立车辆。

13次有效双目观测对应3辆独立乘用车，其中2辆有多个视角，1辆仅单视角；聚合后的场景倍率为93.8617，是旧值的4.00491倍。机器人资产、质量、惯性和控制参数保持米制原值。高斯根变换、可见/碰撞网格顶点、障碍代理、地图原点/网格间距/高度、场景边界及总览相机同步变换；机器人接地偏移0.29米和基本飞行AGL3米保持物理单位。

导航地面高度改为按实际三角面插值，避免地图重标尺度后用最近顶点高度制造虚假悬空/穿透判断。高斯机身净空重新计算，同时保留原有保守禁入约束。

**这仍不是实测标定。** 车辆长4.5米是类别先验，不是已知车型CAD或现场测量；参考车辆集中在一个停车区，且一辆仅单视角。采用±30%宽不确定范围，`metric_calibrated=false`，`status=ESTIMATED_NOT_MEASURED`，真实控制点RMSE留空。报告建议的关键尺寸实测误差≤5%没有被证明。

## 报告中本轮落实的部分

| 报告建议 | 本轮结果 |
|---|---|
| 统一Sim(3)，不缩标准机器人 | 一份`alignment.json`记录尺度、旋转、平移；实际USD根变换及包围盒检查通过 |
| 视觉、碰撞、导航同坐标 | 三层静态资产和地图共同缩放，机器人米制偏移单独保持 |
| 保留原PLY与依据 | 原始PLY不改；同场景13次观测、对象分组、身份审核、失败候选及旧索引保留 |
| 不把缺参照写成已恢复米制 | 禁止跨场景深度先验通过生产入口；无同场景依据返回`NO_METRIC_REFERENCE` |
| 多个独立参照，检查误检 | 3辆乘用车；工业拖车/标牌误检不作为汽车长度标尺；缺少身份审核的结果不能通过入口 |
| 物理和Agent分别验收 | 实际尺寸/变换审计、十实体物理守卫、真实模型动作回执分别检查 |
| 真实测量与估计分开 | RMSE留空、5%精度未达证，静态代理仍是近似几何 |

USD单位语义核对自[OpenUSD官方单位说明](https://openusd.org/dev/api/group___usd_geom_linear_units__group.html)：单位是Stage级元数据，引用不同单位资产时仍需正确变换，不能仅修改元数据便宣称顶点已对齐。物理设置继续锁定已验证的[Isaac Sim 5.1流程](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/physics/simulation_fundamentals.html)，没有为本次修复更换引擎。

报告中的SLAM、深度/LiDAR一致性、移动机械臂抓取和协作清障是后续独立工作，未作为本轮完成项。当前Agent仍使用结构化局部范围观测和PhysX自身状态，不宣称完成自主SLAM。

## 可复核产物与入口

- 当前索引：`/home/dataset-assist-0/datasets/derived/scene002_automatic/scene_index.json`。
- 当前配置/Sim(3)：`scene002_scale_review/aligned_scene_01/scene_config.json`与`alignment.json`。
- 同场景证据：`scene002_scale_review/same_scene_scale.json`和`reference_identity_review.json`。
- 真实任务：`runs/scene002_scale_aligned_live_01`；51次真实模型响应、18个动作全部成功，10台均运动约5.69～6.35米。
- 9910次机器人地表检查无异常，高斯机身守卫无异常，接地偏差约−2.09～+1.46厘米（相对共用Mesh，不是实测地面误差）。
- 地面/空中同类最小间距约10.18/10.16米；模型决策错误、模型错误和动作拒绝均0。
- 本地/服务器76项回归；严格录像核验检查十个ID、每台实际位移、图像文件和凭据不进入记录。

本地前后对照`D:\Dsh\works\scene002_scale_alignment_comparison.png`：同一源坐标相机、同一车辆背景与共用地表，原生渲染机器人根缩放均1。灰色局部地表用于消除高斯路面残影遮挡。它是静态比例审计，不冒充任务运动证据。Carter包围盒前后约0.672米，参考车辆源长度在两倍率下分别约1.10/4.41米。

新录像`D:\Dsh\works\scene002_scale_aligned_deepseek.mp4`，1920×1080、30fps、32.8秒，SHA256 `99B581BAB44DA5A9054227FAD843BEF8A96F40C22B1ABBCE8D3272981C1DAA9C`。同一运行的任务仿真时间32.767秒，视频末尾采样间隔使封装时长略长。

## 自动化的边界与拒绝项

新PLY不再套用另一场景的倍率。检测和双目量尺自动进行，参照身份由Agent图像检查绑定到源哈希和捕获记录；不需要用户每次手选A/B/C或随意倍率。若没有可信同场景参照，流程生成诊断后停止比例验收，不能凭空恢复真实米制。

```bash
# 复用已审核的本场景尺度；相同输入/算法/证据命中缓存
python -m tools_v8.prepare_full_scene \
  --source-ply /home/dataset-assist-0/datasets/incoming/ply_scenes/scene_002/scene_002_citygaussian.ply \
  --visual /home/dataset-assist-0/datasets/derived/scene002_nurec/scene002.usdz \
  --scene-id scene_002 --robots 10 \
  --output /home/dataset-assist-0/datasets/derived/scene002_automatic \
  --scale-evidence /home/dataset-assist-0/datasets/derived/scene002_scale_review/same_scene_scale.json
```

保留的失败记录包括：工业标牌被检测为汽车、原生1920检测没有有效车辆、过近视角高斯失真、原始路面遮住小机器人。最后采用1280检测产生的13次真实车辆观测，并明确保存不同试验。旧23.44配置不能再通过全场景任务资产验证。

既有网格被整体重标尺度，没有生成更精细的真实几何：导航网格间距约0.801米，旧拟合和补缝误差也按倍率放大并记录。不能由比例修正进一步宣称全场景碰撞精确、5–10厘米视觉-几何一致，或近景纹理已恢复。
