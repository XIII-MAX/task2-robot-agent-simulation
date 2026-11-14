# 3DGS 导入、物理属性与机器人比例验收

2026-11-14，参照用户提供的《3DGS PLY 导入 Isaac Sim 5.1 物理属性与真实尺度对齐可验证操作指南》。当前实现与实际测试使用 CrossFly `yingzhouyuan` 配套 PLY/Mesh。用户已确认没有米制轨迹、标定、CAD 或实测长度。

**结论：导入单位/变换和标准机器人几何已验证，原始 Mesh 地面与障碍接触已验证；G2 绝对真实尺度及 G4 中的真实场景比例仍缺少测量依据，不能宣称 G0～G4 全部通过。**

| 关卡 | 状态 | 证据与边界 |
|---|---|---|
| G0 输入 | PASS | 官方 SHA256 已核对；原始 Gaussian PLY 与三角 Mesh 分开，SH0 兼容转换保留源参数。沿用 `results/crossfly_quality/asset_audit.json`。 |
| G1 原生渲染 | PASS | NuRec 原生多视角已验收；本轮没有重建或变更高斯参数、纹理。见 CrossFly 画质说明和本轮截图。 |
| G2 真实尺度 | BLOCKED | `UNVERIFIED_METRIC_SCALE`；源坐标暂按米使用，实际长度误差与标定 RMSE 均不能填造。 |
| G3 碰撞 | PASS（测试区域） | 原始 Terrain 落体、原始 SceneObstacles 垂直面撞击；PhysX 回报实际碰撞路径；禁用碰撞后两者都穿过。不能推广为整个扫描的每个墙角和孔洞都已正确物理化。 |
| G4 机器人 | 部分通过，整体 BLOCKED | 10 台实例与原始 SI USD 的包围盒、关键 Link 尺寸一致，父级无额外缩放。没有实测环境参考，不能证明场景与真实机器人的绝对比例。 |
| G5 动态环境 | 不在本轮范围 | 质量明确的独立探针用于验证接触；没有声称静态扫描里的门、椅子已自动成为可操作刚体。 |

## 已落实的修复

1. 显式约定 `visual=source`、`terrain/obstacles/navigation=world`。已经烘焙到世界坐标的碰撞顶点不再施加视觉 Sim(3)；若资产声明为 source，导入器仅将该层变换一次。机器人始终独立于环境缩放。
2. 资产前置校验拒绝非法 Sim(3)、非单位四元数、未知坐标框架、未烘焙导航坐标和非法摩擦/恢复系数。
3. 静态 Mesh 明确启用 CollisionAPI，明确 `approximation=none`，保留原三角面，不加自由刚体；明确 rest offset 为 0。物理材质为仿真假设值：静摩擦 0.8、动摩擦 0.65、恢复系数 0；不是由 PLY 测得。
4. 每次真实导入自动写 `import_audit.json`：米制/Z-up、视觉与 NuRec 子节点有效变换、碰撞顶点和面片、世界父级变换、源机器人单位及 SHA256、实例和关键 Link 尺寸、刚体质量和 Collider 清单。接地守卫从原始几何最低点自动取得偏移，替换固定高度常数。单位/尺寸/重复缩放不变量失败会阻止运行。
5. 米制标定入口使用 Umeyama Sim(3)，要求同源哈希、可追溯控制点、不共线、至少两组独立实测长度和误差验收；拒绝把训练点重复当检查点、把同一长度换 ID 当多个参考。没有真实参考时保持未验证，不再凭目测改机器人尺寸。

当前机器人原始资产：

| 资产 | 导入前轴对齐尺寸（米） | 额外检查 |
|---|---|---|
| Carter v1 | 约 0.6715 × 0.6263 × 0.6628 | 驱动轮/机身 Link 与源 USD 一致；轮轴关节中心间距约 0.62841，控制器使用 0.6284。没有拿 Nova Carter 的产品尺寸替代 Carter v1。 |
| Crazyflie cf2x | 约 0.10908 × 0.07642 × 0.02718 | 机体与源 USD 一致；源刚体质量合计约 0.0282 kg，与控制器一致。 |

尺寸是原始标准 USD 几何及其 SI 元数据的审计结果，不是本项目对真实硬件做的卡尺测量。转弯、倾斜后的世界 AABB 不作为固定机身宽高；严格检查在物理启动前、机器人自身坐标系中进行。

## 动态验收

- T01：边长 0.2 米、质量 1 kg 的方块从原始地面上方释放；最后中心约 −0.11453，采样地面约 −0.21566，底面误差约 +1.13 毫米；PhysX 接触路径包含原始 `/World/Collision/Terrain`。禁用地面/障碍碰撞后下落到约 −43.68，未被隐藏的兜底地面托住。
- T02：边长 0.16 米的方块，以 0.5 m/s 接近从原始 Mesh 自动选出的垂直面；为隔离墙碰撞，探针禁用重力。最近中心法向间距约 0.08160；接触路径包含 `/World/Collision/SceneObstacles`。禁用碰撞后有符号距离约 −0.79992，穿过目标面。视频用原始 Collider 几何显示该内部测试区，避免源高斯遮住机位；没有把它冒充外观高保真渲染。
- T03/T04：真实门洞通行尺寸和独立真实尺度复核为 BLOCKED，因为无实测参考。没有用一扇“猜测 2 米”的门代替测量。
- T05：十台机器人导入单位、根/祖先缩放、源几何与关键 Link 对比通过。合成的一米虚拟标尺仅说明仿真世界单位，不是实测场景标定依据。
- 22 秒全队运动：十台位移 2.764～4.455 米；6680 次地表检查违规 0，高斯机身违规 0；相对共用 Mesh 接地偏差约 −1.95～+1.46 厘米。运动期间位姿写入 0。该内部一致性不是相对真实地面的误差。

本轮物理探针、尺寸图和全队回归均未调用模型。探针 v1 曾因物理初始化后添加接触报告导致撞墙回调缺失而判失败；没有采用其结果。修正为初始化前设置后 v2 接触通过；v3 的录像机位仍受遮挡，v4 通过网格射线自动选择无遮挡观察机位。失败和中间记录仍保留在 runs。

## 文件与复现

当前新配置：`/home/dataset-assist-0/datasets/derived/crossfly_yingzhouyuan_v2/scene_config.json`。`alignment.json` 保存实际使用的单位 Sim(3)、未标定状态和源哈希。视觉、原始三角形、UV 和导航资产继续引用已验收 v1，没有重写源文件。

开发机项目目录下：

```bash
# 完整实际接触验收；输出目录必须不存在
/home/batchcom/miniconda3/envs/env_isaaclab/bin/python -m tools_v8.verify_scene_physics \
  --config /home/dataset-assist-0/datasets/derived/crossfly_yingzhouyuan_v2/scene_config.json \
  --output runs/physics_probe_new

# 标准机器人 + 1 米虚拟标尺
/home/batchcom/miniconda3/envs/env_isaaclab/bin/python -m tools_v8.capture_robot_size \
  --config /home/dataset-assist-0/datasets/derived/crossfly_yingzhouyuan_v2/scene_config.json \
  --output runs/robot_size_new
```

真实参考将来可用时，通过 `tools_v8.fit_metric_calibration --references measurements.json --source-sha256 ORIGINAL_SHA256 --output alignment_measured.json` 生成标定报告。JSON 要求 `source_ply_sha256`、`reference_provenance`、配对 `source_points/world_points_m` 和 `independent_lengths`（每条有 id、两源端点、length_m、provenance）。默认控制点 RMS 阈值 0.02 米、独立长度误差上限 5%，可收紧；这是工程验收阈值。数学实现用合成数据测试，不是当前场景的实测标定。该工具仅拟合与验收报告，不能只替换视觉根比例而漏改碰撞、地图和机器人出生点。

完整证据在服务器 `runs/crossfly_physics_contract/`：`probe_v4` 的接触记录、T01/T02 视频、Collider 图和 `simulation.usda`，`fleet_v2` 的十机器人回归，`size_v2` 的标尺图。`simulation.usda` 是同开发机可打开的集成 Stage，依赖原场景和机器人资产绝对路径，未宣称为可携带的完整 USDZ 包。小型审计副本见 `results/physics_scale/`。

官方边界：[Isaac 5.1 单位与坐标约定](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/reference_material/reference_conventions.html)、[静态/动态碰撞及物理材质](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/physics/simulation_fundamentals.html)、[PhysX 接触报告](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/107.3/extensions/runtime/source/omni.physx/docs/api/python.html)。
