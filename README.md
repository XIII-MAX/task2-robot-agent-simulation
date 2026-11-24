# ATLAS 机器人 Agent 控制台

当前演示在同一 `scene_002` 中运行。五组无人机与地面车完成空地巡检，G4 通过实际相机与视觉模型识别占道物。系统动态选定 H1 入口和 Franka 工位，H1 现场复检后发出作业许可，Franka 抓取同一实体，H1 与 G4 复验后解除异常。导演镜头、协作分屏、传感器和 Agent 通信均在原控制台显示。

当前入口为 `closed_loop_v8`，启动、恢复和验收工具在 `tools_v8`。历史文档见 [README_V8.md](README_V8.md)。

## 从干净检出复现

在 Ubuntu RTX 主机准备 Python 3.11 和 Isaac Sim 5.1。实跑环境为 Python 3.11.14、Isaac Sim 5.1.0、Isaac Lab 0.50.2 和 PyTorch 2.7.0 CUDA 12.8。安装 Isaac Sim 请按其 5.1 版说明。 [NVIDIA Isaac Sim 5.1 Python 安装](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_python.html)

```bash
git clone https://github.com/XIII-MAX/task2-robot-agent-simulation.git
cd task2-robot-agent-simulation
git switch --detach atlas-director-2026-11-24
mkdir -p runs/restore
gh release download atlas-director-2026-11-24 --repo XIII-MAX/task2-robot-agent-simulation \
  --dir runs/restore --pattern atlas-scene002-assets.zip --pattern SHA256SUMS.txt
(cd runs/restore && sha256sum --ignore-missing --check SHA256SUMS.txt)
python -m tools_v8.restore_atlas_demo runs/restore/atlas-scene002-assets.zip
```

Release 内有工位 NuRec USDZ、碰撞网格、导航图、纹理及演示使用的 Carter 和 Crazyflie 资产。恢复工具逐项校验并生成本机路径。H1、Franka 和 H1 步态使用 Isaac Sim 5.1 的官方资产源，可以通过 `python -m tools_v8.prepare_maintenance_assets <缓存目录>` 提前缓存。完整缓存准备好后，可用 `TASK2_MAINTENANCE_ASSETS` 指定其目录。没有 GitHub CLI 时，可从 Release 手动下载上述两个文件。 [当前演示 Release](https://github.com/XIII-MAX/task2-robot-agent-simulation/releases/tag/atlas-director-2026-11-24)

### 配置模型

将 `config/llm.example.json` 复制为 `config/llm.local.json`，配置实际可用的 `base_url` 与 `model`。将密钥放在 `api_key_env` 指定的环境变量。巡检与调度需要支持工具调用的模型，G4 相机需要支持图片输入的模型。可设独立的 `vision_profile`，或让默认 profile 同时提供两种能力。当前实跑使用 DeepSeek 兼容网关 `https://ai.ctaigw.cn/v1` 的模型部署 `2d5c0d9e70d3438795372f567308cc3a`。该部署需要已有访问权限。 [模型配置字段说明](docs/LLM_CONFIG.md)

### 启动

在已激活的 Isaac Sim 环境中执行。

```bash
export TASK2_PYTHON="$(command -v python)"
export TASK2_SCENE_INDEX="$PWD/.atlas-data/scene_index.json"
export TASK2_ASSET_ROOT="$PWD/.atlas-data/assets"
bash tools_v8/start_console.sh --no-browser
```

在开发机浏览器打开 [ATLAS 控制台](http://127.0.0.1:31880/)，等待场景就绪。开启「协作分屏」与「导演镜头」，再点击「启动真实 Agent」并确认任务。首先显示全景和五组分区实景，发现异常后切到工位近景。停止使用 `bash tools_v8/stop_console.sh`。

### 核验

```bash
python -m unittest discover -s tests_v8
run=$(python -c 'import json; print(json.load(open("runs/console_current.json"))["run"])')
python -m tools_v8.verify_atlas_run "runs/$run/recording"
```

验收检查五组实际到点、十条交接、真实模型回执、导演机位，以及同一物体的动态部署、H1 授权、抓取与清障复验。Release 也提供导演镜头 MP4 和可用同一验收命令读取的证据包。覆盖按实际到达的规划分区统计。物体初始位置与模型响应时延会随运行变化。
