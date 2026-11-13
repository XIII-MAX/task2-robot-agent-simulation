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