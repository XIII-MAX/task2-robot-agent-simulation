# Isaac Sim 集成里程碑（2026-11-13）

## 已打通链路

```
交接包的 Agent 编排层（A2A / MCP / 世界模型 / 任务 DAG / 搜索调度）
        ↓ HTTP /sense /move /execute /capture
Isaac Sim 5.1 headless（RTX 4090，Isaac Lab 0.50.2 环境）
        ↓
场景占位：地面 + 行人目标 + 2 地面机器人 + 2 空中相机 Agent
```

- 新增代码：`closed_loop_v7/isaac_adapter.py`（Isaac 封装）、`isaac_environment.py`（HTTP 环境 + 主线程执行器）、`run_isaac.py`（启动闭环）。
- 验证结果：
  - 查询链路 8/8 检查通过（A2A card、能力查询、4 设备应答、空查询、MCP 发现/工具/空中查询、时间戳）。
  - 完整搜救任务：**4/4 任务完成、1/1 对象获救、43 ticks、14 次 mock LLM 决策**。
  - 任务完成节拍：SEARCH_EAST 23、SEARCH_WEST 28、verify-P1 33、rescue-P1 43。
- 运行目录：`/home/dataset-assist-0/task2-work/runs/isaac_mission_20261113_034846`
- 启动方式：
  ```bash
  cd /home/dataset-assist-0/task2-work
  PY=/home/batchcom/miniconda3/envs/env_isaaclab/bin/python
  $PY -u local_tools/run_isaac_mission_mock.py
  ```

## 当前占位与限制

- 机器人仍是**运动学占位体**（primitive），不是 Isaac Lab 真实机器人资产；后续替换为 UGV/UAV/机械臂articulation。
- 场景是简单 primitives + 默认地面，**不是 3DGS 场景**；`IsaacAdapter` 已预留 `scenario["scene_usd"]` 引用位，等任务一/场景人员提供 USD/USDZ 或 3DGS 渲染接口后替换。
- 相机/光照仍偏暗（overview 基本黑色），需要调 camera pose/clipping/lighting；不影响逻辑闭环。
- 无真实模型 API，当前用 mock LLM；真实 Kimi/XINGCHEN 接入后再验证 LLM 延迟/降级。
- 3DGS 资产与任务一接口尚未提供（服务器上未发现 3DGS/USDZ/PLY 资产）。

## 下一步

1. 与任务一/3DGS 负责人对接：资产格式（USDZ/USD/PLY）、坐标/尺度、物理代理、渲染接口。
2. 修正渲染（相机姿态、光照、overview、传感器帧），让演示达到可展示质量。
3. 在 `task2-work` 增加 task2 运行时/局部拍卖/故障注入/千台逻辑 Agent 测试，保留当前 handoff 编排为上层。
4. 将占位机器人替换为 Isaac Lab 机器人资产（UGV、UAV、移动机械臂）。
## CrossFly 开源 3DGS 场景测试（2026-11-13）

- 数据源：ModelScope `bozhi233/CrossFly`（Apache 2.0，两个小场景）
- 已下载到持久卷：`/home/dataset-assist-0/datasets/CrossFly/{yingzhouyuan,yinluyuan}`
  - `yingzhouyuan`: 3dgs.ply（899MB，13,860,573 Gaussians）+ mesh.ply（8.3MB，231,066 verts / 402,586 faces）
  - `yinluyuan`: 3dgs.ply（1.59GB，24,554,157 Gaussians）+ mesh.ply（7.1MB，188,251 verts / 337,275 faces）
  - SHA256 已与 ModelScope 列表一致。
- 数据特征：
  - `mesh.ply` 是**碰撞/几何网格**，不是带纹理的可视化资产；yingzhouyuan 范围约 70.65×65.23×16.16m，yinluyuan 约 81.06×71.19×15.37m；网格非水密、无顶点色。
  - `3dgs.ply` 是标准 3DGS 属性（xyz/normal/f_dc/opacity/scale/rot）；主体高斯范围约 30×28×10m，存在少量远端离群点；与 mesh 同一坐标系/米制。
- 已完成：
  - `IsaacAdapter` 支持 `scene_mesh_ply`：用 trimesh 读入并在 Isaac 里生成 USD Mesh + CollisionAPI/MeshCollisionAPI；场景可参与物理。
  - 支持 `scene_points_npz`：从 3DGS PLY 采样 40 万点（SH DC→RGB）生成 UsdGeom.Points 预览；已验证 Isaac 能渲染出场景点云。
  - 新增场景配置：`closed_loop_v7/scenario_definitions/crossfly_yingzhouyuan.json`（2 地面 + 2 空中，80×80m 区域）。
  - 点云预览图：`/home/dataset-assist-0/datasets/CrossFly/yingzhouyuan/3dgs_preview.png`（本地副本 `D:\Dsh\works\crossfly_3dgs_preview.png`）。
- 关键限制：
  - Isaac Sim 5.1 **没有原生 3DGS/splat 渲染扩展**；`UsdGeom.Points` 只能做稀疏点云近似，视觉质量不足。
  - 已克隆 3DGRUT 到 `/home/dataset-assist-0/tools/3dgrut`；其 `ply_to_usd` 产出 NuRec USDZ（自定义 UsdVolVolume 数据），需要 NuRec/Isaac 渲染侧支持，且安装/转换依赖 CUDA toolkit（当前服务器无 nvcc）。
  - 碰撞网格视觉是灰色粗糙网格，不能直接作为演示画面。
- 结论：数据可用、碰撞层已接入 Isaac；**真正的 3DGS 演示渲染需要 3DGRUT/NuRec 服务或第三方 3DGS 渲染器**。需要任务一/3DGS 负责人提供 3DGRUT 服务地址/API key，或确认允许我安装/构建 3DGRUT。