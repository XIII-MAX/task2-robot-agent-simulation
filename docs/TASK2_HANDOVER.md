# 任务二（3DGS 场景 + 异构多 Agent 编排）交接文档

> 交接日期：2026-11-13  
> 交接对象：下一任开发/接手同学  
> 当前工作目录：`D:\Dsh\works`（本地 Windows；实际代码和数据以服务器为准）  
> 服务器状态文档：`/home/dataset-assist-0/TASK2_SERVER_STATE.md`

---

## 0. 一句话现状

已经把交接包的 **多 Agent 编排层**（A2A / MCP / 世界模型 / 任务 DAG / 搜索调度）接到 **Isaac Sim 5.1** 上，并在两套场景里跑通：

- CrossFly 开源场景：4 Agent 搜救任务 4/4 完成；
- 用户提供的 `scene_001` 3DGS PLY 场景：4/4 任务完成、1/1 对象获救、33 ticks、11 次 mock LLM 决策；
- 已经能输出任务回放视频。

**但还没有做到真正的 3DGS splat 实时渲染**：Isaac Sim 5.1 不原生渲染 3DGS，当前视频里的背景仍是 3DGS PLY 采样点云；机器人模型来自 Isaac Lab USD 资产，但视频里是 3D 模型精灵合成，不是 Isaac 场景里的实时实体机器人。详见第 8 节。

---

## 1. 开发机 SSH 登录

### 1.1 登录指令

```bash
ssh -p 30914 batchcom@124.225.178.29
```

在 Windows PowerShell / cmd 中同样可用：

```powershell
ssh -p 30914 batchcom@124.225.178.29
```

### 1.2 登录方式说明

- 当前使用 **SSH key 登录**，不需要密码；
- 如果新机器没有对应私钥，需要管理员把新公钥追加到服务器：
  ```text
  /home/batchcom/.ssh/authorized_keys
  ```
- 自动化/免交互登录可用：
  ```bash
  ssh -o BatchMode=yes -p 30914 batchcom@124.225.178.29
  ```
- 登录时可能看到：
  ```text
  /home/batchcom/.bashrc: line 1: /generate_container_user: No such file or directory
  ```
  这是容器启动脚本的小问题，**不影响使用**。

### 1.3 文件上传/下载

```bash
# 上传
scp -P 30914 local_file batchcom@124.225.178.29:/home/dataset-assist-0/...

# 下载
scp -P 30914 batchcom@124.225.178.29:/home/dataset-assist-0/... local_file
```

注意：`scp` 的端口参数是 **大写 `-P`**。

---

## 2. 开发机资源与持久化路径

### 2.1 机器配置

| 项目 | 当前值 |
|---|---|
| 系统 | Ubuntu 22.04.5 容器 |
| CPU | cgroup 28 vCPU |
| 内存 | 120 GiB cgroup |
| GPU | **2 × RTX 4090 24GB**（不是 A800） |
| 驱动/CUDA | 580.126.20 / CUDA runtime 13.0 |
| nvcc/CUDA toolkit | **没有** |
| 持久磁盘 | `/home/dataset-assist-0`，500G NFS |
| 系统盘 | `/` 约 50G overlay，**非持久** |
| `/tmp` | 非持久，不要放重要数据 |
| `/home/dataset-fs-0` | root 所有、当前不可写/未挂载，不要使用 |
| ulimit nofile | 1024 |
| 可用工具 | scp、curl、git；**没有 rsync / tmux** |

### 2.2 必须遵守的持久化规则

- 代码、数据、日志、结果统一放：
  ```text
  /home/dataset-assist-0/
  ```
- **不要**把重要文件放 `/`、`/tmp`、`/home/batchcom` 以外的系统盘；
- 长任务用 `nohup` / `setsid` 起后台，不要依赖交互终端；
- 不要多个 Isaac 实例同时抢 GPU，建议一次最多 1～2 个。

### 2.3 关键路径

```text
/home/dataset-assist-0/
├── world-model-orchestration/        # 交接包原始基线，只读，不要改
├── task2-work/                       # 当前工作副本（git 仓库）
├── datasets/
│   ├── CrossFly/                     # 开源 3DGS 数据（2.5G）
│   └── incoming/ply_scenes/           # 用户提供 scene_001/scene_002 PLY（3.5G）
├── assets/isaac_robots/               # Carter/Crazyflie 等 Isaac USD 资产
├── assets/robot_geometry/             # 从 Isaac 场景导出的机器人网格 npz
├── assets/robot_sprites/              # 3D 模型软件渲染精灵
├── tools/3dgrut/                      # 已 clone 的 3DGRUT（未完成安装/转换）
├── backups/handoff_upload.tar.gz      # 交接包上传备份（29M）
└── TASK2_SERVER_STATE.md              # 服务器接管记录
```

---

## 3. 项目位置与 Git 版本

### 3.1 基线（不要改）

```text
/home/dataset-assist-0/world-model-orchestration
```

这是最早从交接包上传的原始基线，**不要修改**。

### 3.2 当前工作副本

```text
/home/dataset-assist-0/task2-work
```

已初始化 git，提交历史：

```text
34a2f3e scene001: add user 3DGS scenario + collision proxy + mission smoke
c30123b crossfly: load collision mesh + 3DGS point preview; add crossfly scenario
3352c00 isaac: add closed_loop_v7 adapter/environment/runner; mission smoke passed
5c7ed49 baseline: handoff package on server + generic smoke
```

查看状态：

```bash
cd /home/dataset-assist-0/task2-work
git log --oneline
git status
```

`runs/`、`__pycache__/`、`local_tools/` 等在 `.gitignore` 中；运行结果不提交。

---

## 4. 数据与场景资产

### 4.1 CrossFly 开源 3DGS 数据

来源：ModelScope `bozhi233/CrossFly`，Apache 2.0，两个小场景：

```text
/home/dataset-assist-0/datasets/CrossFly/
├── yingzhouyuan/3dgs.ply     # 899MB，13,860,573 Gaussians，SH3
├── yingzhouyuan/mesh.ply     # 8.3MB，231,066 verts / 402,586 faces（碰撞网格）
├── yinluyuan/3dgs.ply        # 1.59GB，24,554,157 Gaussians
└── yinluyuan/mesh.ply        # 7.1MB
```

说明：

- `3dgs.ply` 是标准 3DGS 属性（xyz/normal/f_dc/f_rest/opacity/scale/rot）；
- `mesh.ply` 是**碰撞/几何网格**，不是带纹理的视觉资产；
- CrossFly 的 mesh 范围约 70×65m 和 81×71m，3DGS 核心范围约 30m；没有原生相机位姿文件；
- 已用 `mesh.ply` 在 Isaac 里生成 USD Mesh + CollisionAPI，可作为碰撞层。

### 4.2 用户提供的 `scene_001` / `scene_002`

用户下载的 `PLY文件压缩包.zip` 已解压到：

```text
/home/dataset-assist-0/datasets/incoming/ply_scenes/
├── scene_001/scene_001_citygaussian.ply    # 992MB，4,000,000 Gaussians，SH3
├── scene_002/scene_002_citygaussian.ply    # 992MB，4,000,000 Gaussians，SH3
└── ... 原始嵌套 zip 仍在同一目录
```

**关键结论**：

- 两个 PLY 都是标准 3DGS（62 float/点），**没有碰撞 mesh**；
- 垂直轴是 **Y 方向（Y-down 类）**，不是我们原先假设的 Z-up；
  - 显示器/视频里使用的变换：
    ```text
    display_x = source_x
    display_y = source_z
    display_z = -source_y
    ```
- 用户确认尺度不确定，当前按 **1 单位 ≈ 1 米**处理；scene_001 核心约 19.5×7.1×12.2m。

### 4.3 为 scene_001 生成的辅助文件

```text
/home/dataset-assist-0/datasets/incoming/ply_scenes/scene_001/
├── scene_001_preview.png                 # 外部点云预览
├── points_sample.npz                     # 279,489 点，给 Isaac 点云预览
├── scene_001_collision_proxy.ply          # 616 verts / 924 faces，地面 + 76 个障碍盒
├── scene_001_collision_proxy.json         # 代理参数
└── ... 原始 PLY
```

⚠️ `scene_001_collision_proxy.ply` 只是从点云高度阈值近似生成的**代理碰撞**，精度有限。若任务一方提供真实碰撞 mesh，应替换。

### 4.4 Isaac Lab 机器人资产

已下载到：

```text
/home/dataset-assist-0/assets/isaac_robots/
├── carter/
│   ├── carter_v1.usd
│   ├── Props/...              # carter_main / wheels / caster 等
│   └── configuration/...
└── crazyflie/
    ├── cf2x.usd
    └── configuration/...
```

说明：

- 资产来自 Isaac Sim 5.1 Nucleus 镜像（S3 HTTP），已手工补齐 Carter 的 props；`materials.usd` 仍缺失，但几何可加载；
- 机器人网格已导出到：
  ```text
  /home/dataset-assist-0/assets/robot_geometry/carter.npz
  /home/dataset-assist-0/assets/robot_geometry/crazyflie.npz
  ```
- 软件渲染的 3D 精灵在本地 `D:\Dsh\works\video_data\robot_sprites\`；如果后续要在服务器上继续出视频，需要把这两个 sprite 再上传。
- Isaac UI 里直接加载这些资产时还有相机/材质问题，见第 8 节。

---

## 5. 当前代码结构（最重要）

工作副本 `task2-work` 中，**交接包原有代码**（`closed_loop_v2`～`v6`、`iot_fabric`）基本未改；新增的是 `closed_loop_v7`：

```text
closed_loop_v7/
├── isaac_adapter.py       # Isaac Sim 场景封装
├── isaac_environment.py   # 与交接包协议兼容的 HTTP 环境
├── run_isaac.py           # 在 Isaac 环境中启动 4 Agent 编排
├── scenario_definitions/
│   ├── crossfly_yingzhouyuan.json
│   └── scene_001_outdoor_garden.json
└── ...
```

### 5.1 `isaac_adapter.py`

职责：

- 启动 `SimulationApp(headless=True)`；
- 创建 World / 地面 / 物体 / 相机；
- 支持：
  - `scene_usd`：引用 USD/USDZ（未来 3DGS NuRec 资产用）；
  - `scene_mesh_ply`：trimesh 读 PLY → USD Mesh + `UsdPhysics.CollisionAPI` / `MeshCollisionAPI`；
  - `scene_points_npz`：3DGS 采样点 → `UsdGeom.Points` 点云预览；
- 对外 API：`position / move / visible / tick / capture / capture_overview / reset_episode / close`。

### 5.2 `isaac_environment.py`

- 与交接包的 `/sense /move /execute /step /capture /snapshot /close` 协议兼容；
- HTTP server 跑在后台线程，**所有 Isaac API 调用都通过主线程 executor 串行执行**（Isaac 不允许跨线程调用）；
- 继承 `NeighborEnvironment`，保留交接包原有的感知/通信/任务逻辑。

### 5.3 `run_isaac.py`

- 启动 `isaac_environment`、`mcp_search_adapter`、4 个 `search_enabled_agent`、`search_agent`、`mcp_gateway`；
- 预跑 11 tick 做 Agent 注册和 Leader 涌现，然后跑 mission；
- 输出 `summary.json / final_environment.json / final_agents.json / process_*.log`。

### 5.4 场景文件

- `crossfly_yingzhouyuan.json`：CrossFly 应舟园，2 地面 + 2 空中；
- `scene_001_outdoor_garden.json`：用户 scene_001，2 地面 + 2 空中；
  - 引用 `scene_001_collision_proxy.ply` 和 `points_sample.npz`；
  - 当前 area 20×8m，starts/objects/tasks 都按 scene_001 局部区域配置。

---

## 6. 复现运行命令

### 6.1 Python 环境

```bash
PY=/home/batchcom/miniconda3/envs/env_isaaclab/bin/python
```

版本：Python 3.11.14；Isaac Sim 5.1.0；Isaac Lab 0.50.2；PyTorch 2.7.0+cu128。

（无需 conda activate，直接绝对路径即可。）

### 6.2 运行 scene_001 完整搜救任务（mock LLM）

```bash
cd /home/dataset-assist-0/task2-work
$PY -u local_tools/run_scene001_mission_mock.py
```

- 启动 mock LLM（127.0.0.1:18777）；
- Isaac 环境端口从 31800 开始；
- 运行目录形如：
  ```text
  /home/dataset-assist-0/task2-work/runs/scene001_mission_YYYYMMDD_HHMMSS
  ```
- 关键产物：
  ```text
  summary.json
  final_environment.json
  final_agents.json
  process_isaac_environment.log
  isaac_frames/
  isaac_overview.png
  ```

### 6.3 运行 CrossFly 完整任务（mock LLM）

```bash
cd /home/dataset-assist-0/task2-work
$PY -u local_tools/run_isaac_mission_mock.py
```

运行目录示例：

```text
/home/dataset-assist-0/task2-work/runs/isaac_mission_20261113_034846
```

### 6.4 只启动 Isaac HTTP 环境做接口测试

```bash
cd /home/dataset-assist-0/task2-work
$PY -u -m closed_loop_v7.isaac_environment \
  --port 31500 --seed 1 \
  --scenario closed_loop_v7/scenario_definitions/scene_001_outdoor_garden.json \
  --condition nominal \
  --log-dir /home/dataset-assist-0/task2-work/runs/manual_env_test
```

另开终端跑客户端：

```bash
cd /home/dataset-assist-0/task2-work
$PY -u test_isaac_env.py
```

`test_isaac_env.py` 默认请求 `127.0.0.1:31500`。

### 6.5 启动耗时与资源

- Isaac Sim headless 启动：约 10～20 秒（首次 shader 缓存可能更久）；
- 加场景/adapter：约 15～30 秒；
- 4 Agent mission：约 1～2 分钟；
- 单 Isaac 进程显存约 2～6GB；2×4090 可以并行两个左右，但建议一次一个。

---

## 7. 已经跑通的里程碑与结果

### 7.1 服务器 baseline generic 闭环

```text
/home/dataset-assist-0/task2-work/runs/smoke_20261113_025124
```

- 交接包通用后端闭环 smoke；
- 4/4 任务，33 ticks，11 次 mock LLM 调用，查询检查通过。

### 7.2 CrossFly / Isaac 查询链路

```text
/home/dataset-assist-0/task2-work/runs/isaac_query_20261113_034759
```

- 8/8 查询检查通过：
  - A2A card；
  - 能力查询返回 4 设备；
  - 空查询；
  - MCP discovery / tools / aerial query；
  - 观测时间戳。

### 7.3 CrossFly / Isaac 完整搜救

```text
/home/dataset-assist-0/task2-work/runs/isaac_mission_20261113_034846
```

- **4/4 任务完成，1/1 对象获救，43 ticks，14 次 mock LLM 决策**；
- 8/8 查询检查通过；
- 任务：
  - SEARCH_EAST 23（G2）
  - SEARCH_WEST 28（U1）
  - verify-P1 33（G2）
  - rescue-P1 43（G2）

### 7.4 用户 scene_001 / Isaac 完整搜救（当前主结果）

```text
/home/dataset-assist-0/task2-work/runs/scene001_mission_20261113_045124
```

- **4/4 任务完成，1/1 对象获救，33 ticks，11 次 mock LLM 决策**；
- 8/8 查询检查通过；
- 任务：
  - SEARCH_EAST 22（G2）
  - verify-P1 22（G1）
  - SEARCH_WEST 23（U1）
  - rescue-P1 33（G1）
- 这是当前建议继续使用的基准结果。

### 7.5 视频产物

本地 Windows：

```text
D:\Dsh\works\scene001_mission_replay_3d.mp4
D:\Dsh\works\scene001_mission_replay_3d_preview.gif
```

服务器：

```text
/home/dataset-assist-0/task2-work/results/scene001_mission_replay_3d.mp4
/home/dataset-assist-0/task2-work/results/scene001_mission_replay_3d_preview.gif
```

其他版本（旧）也在同目录：

- `scene001_mission_replay.mp4`（首版，Z-up 错误）；
- `scene001_mission_replay_yup.mp4`（修正 Y-up）；
- `scene001_mission_replay_zoom.mp4`（放大版，2D 机器人图标）；
- `scene001_mission_replay_3d.mp4`（当前版，3D 模型精灵 + 特写 + 缩略图）。

---

## 8. 当前限制与已知坑（很重要）

### 8.1 没有真正的 3DGS splat 渲染

- Isaac Sim 5.1 **不原生渲染 3DGS**；
- 当前视频里的背景是 `3DGS PLY 采样点云`，不是 splat；视觉是占位级别；
- 3DGRUT 已 clone：
  ```text
  /home/dataset-assist-0/tools/3dgrut
  ```
  但未安装/未完成 PLY→USDZ 转换；服务器没有 nvcc/CUDA toolkit；
- 3DGRUT 输出 NuRec USDZ 后，还需要确认 Isaac 侧是否有 NuRec 渲染支持；
- **这是当前最大的视觉阻塞点**。

### 8.2 机器人尚未作为真实 Isaac Actor 跑在场景中

- 用户 scene_001 的实际 Isaac 环境里，机器人仍是 **kinematic 占位体**；
- 视频中的 Carter/Crazyflie 是 **Isaac Lab USD 资产导出的网格 + 软件渲染 3D 精灵**，不是实时 Isaac 场景里的实体；
- 如果需要真实 Isaac 实体机器人，需要：
  - 加载 Carter/Crazyflie USD（注意缺失 materials / 引用）；
  - 用真实 articulation 替代 kinematic prim；
  - 修复相机朝向和场景光照；
  - 重新接传感器渲染。

### 8.3 相机朝向坑（已定位）

- Isaac `lookat_to_quatf(camera, target, up)` 的矩阵约定与 USD camera 前向轴有差异；直接用它设置相机可能看到黑屏/反向；
- 当前 `isaac_adapter.py` 中的 `_update_cameras` / `_setup_overview` 仍使用这种写法，overview 经常是黑的；
- 修复方式：用 `lookat_to_quatf(target, camera, up)` 反向参数，或直接按相机局部轴计算四元数；
- 机器人模型渲染时也踩过这个坑。

### 8.4 用户 PLY 的坐标系

- 垂直轴是 **Y**（Y-down 类），不是 Z-up；
- 当前视频渲染层使用变换：`(x, z, -y)`；
- **Isaac 环境里还没有统一应用这个变换**：`IsaacAdapter` 仍按原始 PLY 坐标加载点云/碰撞代理，因此视频坐标与 Isaac 仿真坐标不一致；
- 后续若要真实物理/传感器，需要在 `IsaacAdapter` 中统一应用 Y-up 变换，并重新生成碰撞代理、场景配置和机器人位置。

### 8.5 场景没有真实碰撞 mesh

- 用户两个 PLY 只有 3DGS，没有碰撞 mesh；
- scene_001 的碰撞代理是“点云高度阈值 + 76 个障碍盒”，不是调查过的真实碰撞；
- 如果物理/导航精度重要，必须让任务一方补真实 mesh/OBB。

### 8.6 实际 Agent 任务执行与原位问题

- 交接包的 `execute_current` 只有距离目标 **>16m** 才会调用 `scene_move`；
- scene_001 场景只有 20m 左右，很多任务在原位执行，实际环境位置几乎不动；
- 当前视频里的机器人轨迹是 **按任务目标/完成时序重建** 的任务回放，不是实际 Isaac 轨迹；
- 如果要“真实移动”，需要：
  - 调整执行阈值/场景尺度；
  - 或修改 Agent 移动逻辑；
  - 或改为真实 RL/导航控制。

### 8.7 Mock LLM

- 当前所有任务使用的是本地 mock LLM（127.0.0.1:18777）；
- 没有真实模型 API；日志中的 LLM 决策/延迟不代表真实模型表现；
- 真实 API 接入点：`XINGCHEN_API_KEY` / `XINGCHEN_BASE_URL` / `XINGCHEN_MODEL`（当前 mock 占位）。

### 8.8 服务器 A800 口径

- 用户曾提到 A800 可用，但**当前开发机只有 2×RTX 4090**；
- 如果 3DGS 训练/渲染需要 A800，请与用户确认 A800 的位置和访问方式。

---

## 9. 下一步优先级建议

### P0：3DGS 视觉链路

目标：把 `3dgs.ply` 变成真正的 splat 画面。

两条路线：

1. **3DGRUT 服务 / NuRec**（首选）
   - 向任务一/用户要 3DGRUT 服务地址 + API key；
   - 或使用 `/home/dataset-assist-0/tools/3dgrut` 本地安装；
   - 输入：scene_001 `3dgs.ply`；
   - 输出：NuRec USDZ / USDV；
   - 验证 Isaac 是否能加载/渲染；
   - 验证通过后，把 `isaac_adapter.py` 的 `scene_usd` 指向 USDZ。

2. **gsplat/离线 3DGS 渲染**
   - 如果 3DGRUT 不可用，可安装 gsplat；需要补 CUDA toolkit；
   - 生成相机视角的 3DGS 帧，再与 Isaac 的机器人帧合成；
   - 适合做演示视频，不是实时传感器。

### P1：真实 Isaac 机器人 + 相机

- 把 Carter/Crazyflie 作为真实 USD Actor 加载进 Isaac；
- 补齐 `materials.usd` 等引用；
- 修复 `lookat_to_quatf`/相机朝向；
- 重新跑 scene_001 mission，输出真实 Isaac 传感器图像；
- 之后再接 3DGS 背景或真实场景。

### P2：task2 核心能力

当前完成的是“交接包编排层 + Isaac 环境”的打通；task2 要求中的以下内容还没正式实现：

- 1000 逻辑 Agent 的 Actor 分片/多路复用运行时；
- 批量 observation/action；
- 局部拍卖 / Contract Net / CBBA；
- lease/epoch/idempotency；
- 异步 LLM gateway + 规则兜底；
- 故障注入/恢复；
- 异构动作 DAG（机械臂/清理/运输）；
- 指标与验收 G0–G4。

### P3：真实模型 API / Web 面板 / 多 seed 验证

- 接真实 Kimi/XINGCHEN；
- 把交接包的 Web dashboard/recording 适配 Isaac；
- 多 seed 稳定性验证。

---

## 10. 常用运维/排障

### 10.1 检查 GPU / 磁盘 / 进程

```bash
nvidia-smi
df -h /home/dataset-assist-0
pgrep -af 'isaac_environment|run_scene001|run_isaac|mock_llm'
```

### 10.2 结束后台任务

```bash
# 尽量先通过 HTTP /close 关闭环境
# 必要时按 PID 清理
kill -TERM <pid>
kill -KILL <pid>
```

不要随便 `pkill -f python`，会误杀其他任务。

### 10.3 端口冲突

- Isaac 环境端口：31500 / 31600 / 31700 / 31800 等；
- mock LLM：18777；
- 若被占用，`run_isaac.py` 的 `--port-start` 可换。

### 10.4 启动日志排查

```bash
# Isaac 报错/相机/资产
grep -E 'isaac_adapter|Traceback|Error|Could not open asset' \
  runs/<run_id>/process_isaac_environment.log | tail -50
```

### 10.5 执行时间

- Isaac 启动/初始化占大头；
- 4 Agent mission 约 1～2 分钟；
- 如果超过 5 分钟仍未完成，先看 `process_isaac_environment.log`。

---

## 11. 交接后第一步 checklist

1. 登录：
   ```bash
   ssh -p 30914 batchcom@124.225.178.29
   ```
2. 检查：
   ```bash
   nvidia-smi
   df -h /home/dataset-assist-0
   cd /home/dataset-assist-0/task2-work && git log --oneline
   ```
3. 复跑一次当前主结果（mock）：
   ```bash
   /home/batchcom/miniconda3/envs/env_isaaclab/bin/python -u \
     /home/dataset-assist-0/task2-work/local_tools/run_scene001_mission_mock.py
   ```
4. 确认 `summary.json` 中：
   - `completed=true`
   - `checks` 全 `true`
   - `tasks=4`
5. 联系任务一/场景负责人，确认：
   - 3DGRUT 服务地址/API key；
   - 是否有真实碰撞 mesh；
   - 3DGS 资产交付格式和时间。
6. 根据第 9 节选 P0/P1 继续。

---

## 12. 关键文件索引

| 文件/目录 | 说明 |
|---|---|
| `/home/dataset-assist-0/TASK2_SERVER_STATE.md` | 服务器接管记录 |
| `/home/dataset-assist-0/task2-work/docs/task2.md` | 任务二 v2.1 规格 |
| `/home/dataset-assist-0/task2-work/docs/ISAAC_MILESTONE.md` | Isaac 集成里程碑 |
| `/home/dataset-assist-0/task2-work/docs/SCENE001_MILESTONE.md` | 用户 scene_001 接入记录 |
| `/home/dataset-assist-0/task2-work/closed_loop_v7/` | 新增 Isaac 集成代码 |
| `/home/dataset-assist-0/task2-work/closed_loop_v7/scenario_definitions/scene_001_outdoor_garden.json` | 当前主场景 |
| `/home/dataset-assist-0/task2-work/local_tools/run_scene001_mission_mock.py` | 当前主复现入口 |
| `/home/dataset-assist-0/task2-work/runs/scene001_mission_20261113_045124` | 当前主结果 |
| `/home/dataset-assist-0/task2-work/results/scene001_mission_replay_3d.mp4` | 当前 3D 机器人版视频 |
| `/home/dataset-assist-0/datasets/incoming/ply_scenes/scene_001/` | 用户 PLY + 代理碰撞/点云 |
| `/home/dataset-assist-0/assets/isaac_robots/` | Carter/Crazyflie USD 资产 |
| `/home/dataset-assist-0/tools/3dgrut/` | 待安装/转换的 3DGRUT |

---

## 13. 备注

- 本文档只记录技术状态，不包含任何 API key/私钥；
- 真实 LLM key、3DGRUT key 由用户/任务一另行提供；
- 交接包原始说明见：
  ```text
  /home/dataset-assist-0/task2-work/00_师弟交接说明.md
  ```
- 如有疑问，先看 `docs/task2.md`、`docs/ISAAC_MILESTONE.md`、`docs/SCENE001_MILESTONE.md`，再按第 6 节复现。

祝顺利。