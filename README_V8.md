# scene_001：实体机器人与可切换模型 Agent

独立开发目录：`/home/dataset-assist-0/task2-real-demo`，原始基准目录保持不变。

当前入口已更新为[自动尺度与共用几何](docs/AUTOMATIC_SCENE.md)：局部可见/碰撞共用Mesh、外围高斯保留、自动车辆尺度估计与资产指纹缓存。配置通过服务器`/home/dataset-assist-0/datasets/derived/scene001_automatic/scene_index.json`读取。下文人工C比例版本和旧视频作为历史结果保留；不要将旧平面的测试通过当作视觉不穿模证据。

早期人工C比例（30）和固定平面版本已被自动准备流程替代；旧视频与[历史验证](docs/GUIDE_REPAIR_VERIFICATION.md)保留。模型设置仍统一到`config/llm.local.json`，详见[统一模型配置](docs/LLM_CONFIG.md)。

## 已实现的链路

ATLAS 提供单独的[人形与机械臂协作清障演示](docs/MAINTENANCE_CELL.md)。

- 用户4M Gaussian PLY通过3DGRUT转为NuRec Volume USDZ，由Isaac5.1真实渲染，与机器人共享RGB相机；不等同于传感器能输出可靠的高斯深度。
- Carter使用实际轮关节速度控制；Crazyflie使用姿态/位置反馈与身体推力/力矩控制。移动过程中不写根节点位姿。
- 四台机器人各有独立Agent上下文、局部观测和记忆。高层工具调用通过动作网关，物理与渲染继续运行；外部模型请求在有界线程池中执行。
- 动作包含action_id、epoch、运行/成功/失败/取消/超时状态；检查能力、任务前置状态、物理距离和对象lease。重复动作不重复执行。
- DeepSeek、Kimi及HTTPS OpenAI兼容服务可通过JSON profile切换；支持每台机器人选择不同profile。私有配置可填写api_key，也可引用密钥环境变量。
- `live`、`mock`和`rule_fallback`明确区分。新`scene001_automatic_deepseek.mp4`使用用户配置网关的真实模型调用并通过动作回执验收；旧v8/C视频为规则运行，Kimi真实服务仍未验收。

## 运行

```bash
cd /home/dataset-assist-0/task2-real-demo
PY=/home/batchcom/miniconda3/envs/env_isaaclab/bin/python
$PY -m tools_v8.launch_demo \
  --scene-index /home/dataset-assist-0/datasets/derived/scene001_automatic/scene_index.json \
  --mode rule_fallback --seconds 45 --output runs/my_physical_demo
```

输出目录必须是新目录。使用`tools_v8.launch_demo`作为验收入口：原生Isaac关闭可能终止解释器，启动器会独立检查summary，而不单凭子进程退出码认定成功。

真实模型配置：编辑服务器`config/llm.local.json`，填写所选profile的base_url、model以及api_key（或api_key_env）。模型ID选择账号实际可用版本。

```bash
$PY -m closed_loop_v8.model_config --config config/llm.local.json
$PY -m tools_v8.launch_demo \
  --scene-index /home/dataset-assist-0/datasets/derived/scene001_automatic/scene_index.json \
  --llm-config config/llm.local.json \
  --mode live --seconds 120 --output runs/my_live_demo
```

缺少密钥或模型配置会在Isaac启动前报错。旧的`--profiles`文件格式与环境变量配置仍兼容；优先顺序见LLM_CONFIG.md。私有llm.local.json已加入Git忽略规则。

只有实际供应商回执绑定到本次接受的机器人动作、所有参与Agent均有动作回执且任务完成，才通过live验收；操作员从公开接口完成任务不能替代模型闭环证据。mock模式始终使用非秘密测试token，不读取或发送生产密钥。

`mock`模式要求显式指定loopback的模型测试服务，服务需支持Chat Completions工具调用。原基线仅输出决策JSON的mock脚本不等同于v8工具调用测试服务。展示预览使用`rule_fallback`即可，无需启动mock服务。

## 控制与观测接口

运行时在`127.0.0.1:31850`提供可信本机控制接口（`--port`可修改），HTTP请求由主仿真线程排队执行。

- GET `/health`、GET `/snapshot`：观察者状态，snapshot含评估真值，不能交给Agent当局部观测。
- POST `/mcp`：JSON-RPC `server/discover`、`tools/list`、`tools/call`。请求头`X-Agent-ID`绑定本次操作的机器人；可用`scene_sense`、`scene_move`、`scene_action_status`及navigate/verify/mark_safe/stop。
- POST `/rpc`：A2A风格`SendMessage`，校验发送者、邻域和messageId去重。
- POST `/close`：停止本次运行。未完成时启动器返回失败。

这是本项目的JSON-RPC/MCP风格适配层，不宣称完成通用MCP/A2A规范认证；v6/v7的原HTTP服务及完整查询链路保留在基线。v8机器人私有对话不会通过snapshot或邻居消息暴露。

示例：

```bash
curl -s http://127.0.0.1:31850/mcp -H 'Content-Type: application/json' -H 'X-Agent-ID: G1' \
  -d '{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"scene_sense","arguments":{"agent_id":"G1"}}}'
```

## 资产准备与录制

现有资产已保存在持久卷。准备脚本均写入派生目录，不修改原PLY与原机器人资产。

生产任务入口要求包含NuRec Volume和有效`.nurec`字段的USDZ，以及有效碰撞terrain NPZ；独立robot_smoke仍可使用空测试场景。录制会检查主镜头和各特写；存在failure.json时，启动器拒绝把已有summary判为成功。

```bash
# 使用隔离导出环境，可补齐Carter材质；下载官方10张纹理。
/home/dataset-assist-0/runtime/nurec-export/bin/python -m tools_v8.prepare_robot_assets

# 完整PLY转码，不需要训练，也未安装CUDA编译器。
cd /home/dataset-assist-0/tools/3dgrut
/home/dataset-assist-0/runtime/nurec-export/bin/python -m threedgrut.export.scripts.transcode \
  /home/dataset-assist-0/datasets/incoming/ply_scenes/scene_001/scene_001_citygaussian.ply \
  -o /home/dataset-assist-0/datasets/derived/scene001_nurec/scene001.usdz --format nurec --no-usd-validate

cd /home/dataset-assist-0/task2-real-demo
$PY -m tools_v8.prepare_scene --local-road --alignment config/scene_alignment.json --output /home/dataset-assist-0/datasets/derived/scene001_c_local
$PY -m tools_v8.render_video --run runs/my_physical_demo --output results/my_demo.mp4 --font /path/to/chinese-font.ttf
```

录制以15Hz保存实际RGB与同刻位姿/动作元数据，输出1920×1080、30fps视频（重复采样帧，不伪造机器人运动）。主镜头与特写来自同一运行；没有机器人精灵或按任务时序重建的轨迹。

`manifest.json`保存场景/模型/控制模式；`events.jsonl`保存局部观测、邻居消息、工具请求与模型回执；`frames.jsonl`将每帧绑定实际位姿；`summary.json`保存完成状态、轨迹距离与模型调用数。

## 验证与边界

```bash
$PY -m unittest discover -s tests_v8 -v
$PY -m tools_v8.robot_smoke --output runs/new_robot_smoke
```

- scene_001未经米制标定。按照用户“机器人偏大”的反馈，将场景比例由3调整为5，机器人实体与惯量不缩放；同取景下机器人相对建筑缩小至此前约60%。
- 地面/障碍来自采样点云的近似代理，任务路线人工检查。不能视为真实测绘mesh、通用SLAM或完整导航验收。
- 感知为明确标记的局部范围结构化观测，RGB单独记录；没有宣称模型从图像识别目标。
- 本轮任务是搜索、到达、复核和标记安全。Carter无搬运机构，演示不包括物理搬运人员。
- Crazyflie使用身体合力/力矩近似飞控，不是逐电机气动模型。
- 1000逻辑Agent PoC与本轮四机器人高保真集成分别评估；不将本演示外推到千台物理实时运行。
