# 用户 3DGS 场景 scene_001 接入里程碑（2026-11-13）

## 数据

- 用户提供 `PLY文件压缩包.zip`（1.7GB），内含两个场景，每个 992MB：
  - `scene_001/scene_001_citygaussian.ply`：4,000,000 高斯，SH degree 3，62 float/点
  - `scene_002/scene_002_citygaussian.ply`：4,000,000 高斯，SH degree 3
- 解压路径：`/home/dataset-assist-0/datasets/incoming/ply_scenes/`
- 没有碰撞 mesh；已从点云生成近似碰撞代理：
  - `/home/dataset-assist-0/datasets/incoming/ply_scenes/scene_001/scene_001_collision_proxy.ply`
  - 616 verts / 924 faces（地面 + 76 个障碍包围盒），仅用于近似物理。
- 点云采样：`points_sample.npz`（279,489 点，用于 Isaac UsdGeom.Points 预览）。

## 已完成闭环

场景：`closed_loop_v7/scenario_definitions/scene_001_outdoor_garden.json`
- 2 地面 + 2 空中 Agent；20×8m 区域；scene_001 点云预览 + 近似碰撞代理。
- 任务结果：**4/4 任务完成、1/1 对象获救、33 ticks、11 次 mock LLM 决策、8/8 查询检查通过**。
- 运行目录：`/home/dataset-assist-0/task2-work/runs/scene001_mission_20261113_045124`
- 任务节拍：SEARCH_EAST 22、verify-P1 22、SEARCH_WEST 23、rescue-P1 33。
- 传感器帧：G1/G2 有画面（点云/地面），U1/U2 仍黑；Isaac 的 UsdGeom.Points 视觉呈大颗粒，不是 true 3DGS splat。
- 外部 CPU 点云预览：`/home/dataset-assist-0/datasets/incoming/ply_scenes/scene_001/scene_001_preview.png`。

## 当前限制

1. Isaac Sim 5.1 不原生渲染 3DGS splat；当前 Isaac 内视觉是稀疏点云近似，**不是演示级 3DGS 画面**。
2. 无碰撞 mesh；碰撞代理是点云高度阈值生成的 76 个包围盒，精度有限。
3. 真正 3DGS 视觉需要 3DGRUT/NuRec 或 gsplat/第三方渲染；
   - 3DGRUT 已克隆：`/home/dataset-assist-0/tools/3dgrut`
   - 服务器无 nvcc/CUDA toolkit；3DGRUT 安装/转换需要补依赖。
4. 单位按经验设为米制；用户确认尺度不确定，当前按场景核心 ~20m 处理。

## 下一步

- 首选：获取任务一/3DGRUT 服务地址与 API key，或允许在服务器安装 3DGRUT/gsplat，完成 true 3DGS 视觉；
- 同时继续：task2 千台逻辑 Agent 运行时、局部拍卖、故障注入、LLM 降级；
- 若用户提供碰撞 mesh，替换近似代理。