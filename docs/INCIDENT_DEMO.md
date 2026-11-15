# scene_002 全场巡检与异常闭环演示

## 当前状态

已获用户授权连接Ubuntu并部署，138项回归测试通过。正式DeepSeek任务 `platform_20261115T142016Z_756957` **完整实跑并通过验收**：十台实体完成285/285个巡检/穿行点，仿真1768.233秒、实际3280.668秒（约54分41秒）。559次模型响应，十台均有匹配成功模型日志的动作收据，决策失败0，结束时模型请求全部收束。

实测异常时间：U1在仿真20秒发现A1，27.43秒由真实模型调用工具选择G1（可达候选G1/G5），55.37秒G1取得原生RGB和PhysX命中证据，58.07秒标记隔离，60.20秒恢复巡检。分派、复核、隔离三个关键工具请求分别匹配实际成功模型响应；见本轮记录的 `incident_critical_action_receipts.json`。完整验收通过后才提升默认场景为 `scene002_incident_demo_20261115`。

完整任务地表检查530550次，地表/高斯机身违规0；实际接地偏差−2.31至+1.46厘米，地面最小同类间距14.67米、空中17.92米。地面完成163点、空中122点；实际姿态名义足迹地面477/477格、空中1713054/1713054格，均100%。**范围为306.03m²已验证地面连通分区，以及1099047.52m²空中扫描包络；名义足迹不等于逐像素可见性、语义检出率或全场地面可通行证明。绝对米制仍未实测。**

正式视频 `results/scene002_incident_demo_20261115_verified.mp4`，100秒、1280×900、15fps，真实原生帧变速剪辑，保留仿真时间、阶段、到点数、实际轨迹和名义足迹；原生取证小窗标注取证时刻，公开决策标注其发生时间。初版 `scene002_incident_demo_20261115.mp4` 保留。Windows交付视频在 `D:\Dsh\works\scene002_incident_demo_20261115_verified.mp4`。

最终视频SHA256：`e6eb3ad7e6453cce43d8d9892224d97710164bb89e3aeaa9e678bbcd2f0ccaeb`，Windows/Ubuntu一致；1500输出帧，963个不同原生源图像（含取证照片）。已抽检取证小窗与最终285/285、100%覆盖和完成阶段，无字幕裁切。

验收：`runs/platform_20261115T142016Z_756957/recording/incident_acceptance.json`；原始摘要/逐帧/模型与工具日志/原生证据在同目录。Windows副本 `D:\Dsh\works\incident_acceptance.json`、`scene002_incident_demo_20261115.summary.json`、`incident_live_G1_rgb.jpg`。本次没有修改原始运行JSON来修正显示。

原生预检 `runs/incident_native_preflight_20261115/acceptance.json`：8150次地表检查，地表/高斯机身违规0；接地偏差−1.36至+1.46厘米，峰值飞行速度2.981m/s。预检不调用模型，不代表全场巡检完成。实际运行控制台Chrome/Playwright检查通过1920×1080、1366×768核心首屏及390×844无横向溢出，运行错误0；本机证据 `D:\Dsh\works\incident_console_actual_qa.json`，区别于早期界面夹具。

## 查看平台

任务完成、视频与记录保存后已重载修正后的源代码。当前控制台与持久查看器运行，新默认场景预热完成，十台实体、`phase=ready`、模型响应0。开发机桌面保留“机器人Agent控制台”窗口和原启停开关，点击“启动真实Agent”可开始新一轮；启动新任务会调用已配置模型。原完整演示记录与视频不受重启影响。

开发机浏览器访问 `http://127.0.0.1:31880/`。从Windows查看可运行：

```powershell
ssh -N -L 31880:127.0.0.1:31880 -p 30914 batchcom@124.225.178.29
```

随后本机浏览器打开同一地址。新预热run：`platform_preload_20261115T152300Z_7782c8`；部署后只读浏览器检查见 `D:\Dsh\works\incident_console_deployed_ready_qa.json`，没有自动启动第二轮付费任务。

## 演示内容

巡检展开 → 20秒后仿真注入一个违规堆放设备箱 → 通过相机视锥、顶部标识观察角度和实际PhysX视线查询发现 → 发现者调用真实模型工具选择实际可达地面响应者，并通过任务总线上报/派单 → 地面中断当前巡检，物理前往复核位、转向告警箱，取得原生RGB及射线证据 → 标记虚拟隔离区域，异常等待人工处理 → 恢复剩余巡检 → 全部到点、实际姿态名义足迹和异常闭环同时满足后才结束。

异常位置不写入初始Agent任务，没有固定G1响应者。`assign_response`由模型调用，执行层核查发现记录、候选响应者可达性和身份；`verify`需要近距原生相机证据、实际PhysX命中和告警标识渲染ROI；`isolate`只允许复核后使用。工具不会修复或搬走设备箱，渲染中箱体仍保留，隔离标记不是机器人布放实体围栏的机械动作。

观测是**带语义标签的模拟传感器**，不是视觉大模型识别；尚未模拟真实检测漏检率或像素分辨率检出阈值。调度使用当前物理位置/导航图公开摘要；模型不能读取其他机器人的私有对话。

## 原场景与物理约束

- 沿用scene_002与十台实体，原始高斯、显示/碰撞网格、场景Sim(3)及机器人尺寸不变，绝对米制仍未实测。
- 空中负责扫描包络，地面只覆盖已验证连通分区，不能把整幅地面当作已验证可通行。
- 演示配置用6mm虚拟针孔机载镜头、更保守的计划足迹余量、3m/s飞行速度上限缩短冗余路线；已通过绑定该配置哈希的开发机实体预检。共285个巡检/穿行点。
- 物理步长保持1/120秒，闭环控制保持；演示录制5fps、元数据逐帧对应，减少渲染开销。UI单独按需采样不推进物理。
- 任务总线为显式仿真通信策略，不声称模拟无线传播。
- 世界模型实验产物仍未启用，证据为当前原生仿真RGB。

## 代码入口

| 文件 | 用途 |
|---|---|
| `closed_loop_v8/incident.py` | 注入、发现、真实模型分派、证据复核、隔离、恢复与完成条件 |
| `closed_loop_v8/agent.py` / `skills.py` | 可选异常工具与权限验证；旧场景不默认提供新工具 |
| `closed_loop_v8/isaac_adapter.py` | 实体告警箱、真实视线查询、地面响应路径、物理转向及原生证据采集 |
| `tools_v8/prepare_incident_demo.py` | 从现有资产自动选取离开巡检通路且有响应路径的异常位置 |
| `tools_v8/preflight_incident_demo.py` | GPU1实体预检；不调用模型，不冒充真实Agent演示 |
| `tools_v8/run_incident_live.py` | 实际DeepSeek任务、等待完整验收、成功后才提升默认配置 |
| `tools_v8/verify_incident_run.py` | 完整任务、99.9%名义足迹、异常事件链、原生证据与模型响应收据核查 |
| `tools_v8/export_incident_demo.py` | 只从通过验收的真实仿真记录生成约100秒变速MP4，标注实际轨迹、时间与公开动作说明 |

已有场景保留。修复了热启动接口固定600秒上限与长任务配置冲突的问题。前端新增阶段条、任务总线标记、异常位置与重新分配任务的时刻过滤；自由查看仍使用独立相机。

运行期间发现完成阶段会被“恢复巡检”分支覆盖，已修复新任务的快照逻辑并增加回归断言；运行时保留原始代码和证据，没有修改历史JSON。对该运行，显示和导出从时间线的实际 `incident_mission_completed` 事件读取完成状态；验收同时要求原始事件日志和快照时间线存在该事件、完整巡检/覆盖达标及全部原生证据。监控通过 `--attach-run` 续接同一个任务，没有重启物理或重复发起任务。原始阶段字段保留用于审计。

## 开发机复现顺序

```bash
cd /home/dataset-assist-0/task2-real-demo
PY=/home/batchcom/miniconda3/envs/env_isaaclab/bin/python
DEMO=/home/dataset-assist-0/datasets/derived/scene002_incident_demo_20261115

"$PY" -m tools_v8.prepare_incident_demo \
 --scene-index /home/dataset-assist-0/datasets/derived/scene002_automatic/scene_index.json \
 --quality /home/dataset-assist-0/datasets/derived/scene002_quality_v2/quality.json \
 --clearance-ply /home/dataset-assist-0/datasets/derived/scene002_scale_review/aligned_scene_01/visual/global_ground_replaced.ply \
 --output "$DEMO"

"$PY" -m tools_v8.preflight_incident_demo --scene-index "$DEMO/scene_index.json" \
 --output runs/incident_native_preflight_20261115

# 以下命令才会调用已有真实模型配置，并停止旧控制台、启动新任务。
# 仅在匹配配置哈希的实体预检成功后允许启动；失败会恢复原场景入口。
"$PY" -m tools_v8.run_incident_live --scene-index "$DEMO/scene_index.json" \
 --preflight runs/incident_native_preflight_20261115/acceptance.json \
 --video results/scene002_incident_demo_20261115.mp4
```

输出目录必须是新目录，脚本拒绝覆盖旧实验。预检不计全场任务完成；正式任务可能因长距离运动和模型延迟耗时，需持续读取实际进度。导出器拒绝未完成任务、mock模型、缺少实际分派/复核/隔离事件、证据哈希不符或物理违规的记录。没有真实通过记录时，不生成“已完成”视频。

已运行任务的监控可用相同参数并添加 `--attach-run <当前run_id>` 续接。它只轮询、验收和导出，不重启控制台、不提交新任务；若控制台切换run则拒绝继续。FFmpeg优先使用PATH，缺少时使用现有 `imageio_ffmpeg` 自带二进制，中文字幕需要Noto CJK。
