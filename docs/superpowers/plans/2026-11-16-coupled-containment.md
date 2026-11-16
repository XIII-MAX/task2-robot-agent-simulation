# 紧耦合围控实施计划

Goal: 在scene_002以十个真实Agent演示搜索、协商、持续跟踪、三地面动态围控，以及观测链失效后暂停和换跟踪者。

Architecture: 独立逻辑Actor＋有界仿真消息路由＋模型合同协商＋本地联合控制；一个原生Isaac物理世界与只读裁判；可选新场景，不覆盖旧模式。

Tech Stack: 现有Python、NumPy/SciPy、Isaac5.1、既有AgentModel配置、原生RGB/PhysX、现有HTML控制台。用户已授权自主执行，采用本会话自行实现和验证。

## Review Focus

- 过期/乱序消息不能复活旧合同：epoch/nonce/TTL与观测年龄测试。
- 单个成员接受或单个发起者COMMIT不能开始：所有必要成员确认/就位/合同一致测试。
- Agent不能用目标真值继续动作：失去观测链后停止/进度清零测试及原生故障注入。
- 网格取整不能吞掉连续目标：精确末段支撑检测及跟踪误差原生检查。
- 模型/通信失败不能生成成功视频：收据、消息链、实际几何/目标位移和守卫验收。

### Task 1: 联合协议、局部控制与裁判

Create `closed_loop_v8/cooperation.py`, `tests_v8/test_cooperation.py`.
Interfaces: `CooperativeActor(actor_id, kind, task, geometry, log)`, `receive(envelope, now)`, `model_observation(now, own_state)`, `apply_model_call(name,args,receipt,now)`, `step(now,own_state,visible_target)`; `LocalRouter.send/deliver`；`ContainmentJudge.update(now,physical_states,target,actor_snapshots)`。
先写失败测试：未知成员/重复角色/未确认拒绝；TTL/nonce/旧epoch；未就位不能GO；跟踪过期停止；缺一地面或目标不动保持失败；换tracker重新确认才恢复；不同私有观测不混用。实现后跑此模块。

### Task 2: 自动场地与原生物理接口

Create `tools_v8/prepare_cooperation.py`, `closed_loop_v8/cooperation_adapter.py`, `tests_v8/test_cooperation_geometry.py`.
Interfaces: 准备器输出新scene_config/index/nav/arena报告；`CooperationAdapter(IsaacAdapter)`提供 `target_state`, `observe_target(actor)`, `move_exact`, `tick`, `observer_rgb`。
先测净空不足拒绝、初始分布与整圈支撑、末段精确坐标、视锥边界；实现真实动态目标受力运动、连续精确导航和原生视线/RGB。GPU1预检：十实体、动态目标位移、原生观测、动态围控路径、守卫0；不得运行时写姿态。

### Task 3: 模型运行器与紧凑遥测

Create `closed_loop_v8/cooperation_run.py`, `closed_loop_v8/cooperation_presentation.py`.
Modify `closed_loop_v8/run_demo.py`, `closed_loop_v8/console.py`，只在cfg.cooperation入口分派。
Interfaces: 沿用run(config, output, mode, seconds, profiles, port, mission, keep_viewer, session)；记录标准frames/events/summary，加 `cooperation_mission`、协议收据、控制来源、故障及裁判审计；`public_snapshot.json`原子更新供控制台读。
先做显式mock主循环测试（不能算真实证据）。再接独立AgentModel会话，按协议状态事件触发，严格工具模式/身份/预算。真实模型失败时安全停止，不伪装规则回退。

### Task 4: 突出协作的首屏

Modify `closed_loop_v8/web_console/{index.html,console.js,console.css}`。
Interfaces: 公共快照匹配现有actors/frame/images/sensors字段；新增角色、合同epoch/确认、观测新鲜度、保持时间及暂停原因。地图/标签使用实测位置；控制台不选成员、不推进仿真。
先用浏览器夹具验证状态切换、旧模式兼容、隐藏页面不绘制；再在Ubuntu实际窗口检查输入/滚动及感知切换。模型私有推理不显示。

### Task 5: 原生预检、正式实跑与导出

Create `tools_v8/preflight_cooperation.py`, `tools_v8/verify_cooperation_run.py`, `tools_v8/run_cooperation_live.py`, `tools_v8/export_cooperation_demo.py`。
预检绑定配置哈希，不调用模型；故障注入验证停止与恢复。实际任务接入现有DeepSeek配置，等待完整结束；验收核对真实工具响应、消息、不同tracker、联合物理几何与移动目标保持、守卫0。通过后才提升默认，导出真实帧短视频；失败不覆盖旧默认/旧记录。

### Task 6: 完成交付

运行必要的完整回归、JS/Bash语法、补丁/凭据检查；核对实际视频；保存代码提交、持久快照、Windows镜像和交接。保持普通桌面控制台可用，关闭仅验收用端口/转发。

自审：覆盖用户紧耦合目标；没有把单进程等同于中央决策；工具交付/人形抓取不在本轮虚构实现；1000容量和跨主机故障仍需另验收。按用户授权继续实施，不等待重复确认。

## 执行结果（2026-11-16）

Task 1—5已实现；原生预检001/002、冷启动与预热复用两次真实DeepSeek运行通过严格验收。最终run为platform_20261116T085854Z_5203a4，四成员独立确认、U3→U2接管、连续10秒、净位移0.994世界米、物理守卫违规0。控制台首屏和实际Ubuntu浏览器交互/回放通过。Task 6回归158项、编译/语法/补丁检查已完成；提交和持久备份见本轮交接。具体范围与G0—G4剩余缺口见docs/COUPLED_CONTAINMENT_DEMO.md。
