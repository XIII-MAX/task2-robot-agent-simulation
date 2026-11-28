# ATLAS 机器人 Agent 控制台

历史 `scene_002` 演示在同一场景中运行。五组无人机与地面车完成空地巡检，G4 通过实际相机与视觉模型识别占道物。系统动态选定 H1 入口和 Franka 工位，H1 现场复检后发出作业许可，Franka 抓取同一实体，H1 与 G4 复验后解除异常。导演镜头、协作分屏、传感器和 Agent 通信均在原控制台显示。

当前入口为 `closed_loop_v8`，启动、恢复和验收工具在 `tools_v8`。历史文档见 [README_V8.md](README_V8.md)。


## 浏览器三维预览与原生串流

当前 `main` 包含在 `scene_001` 部署的渲染加速。实时「场景」视图在支持图形加速的桌面浏览器中优先使用 WebGPU，也支持硬件 WebGL2。鼠标操作在浏览器内更新相机，广角操作期间使用较轻的高斯资源。机器人轻量模型按 Isaac 回传的位置和朝向绘制，关节动作、相机证据和抓取过程可在「导演镜头」查看。原生自由视角支持 NVENC H.264，编码组件不可用时保留图片回退。

预览资源按场景生成。先准备并验证原生场景索引 `scene_index.json` 和它指向的 `scene_config.json`。场景配置引用的 USD 和同名 3DGS PLY，以及 `terrain_npz` 与 `terrain_texture`，需要在生成机器上可读。使用与仿真相同的 PLY、场景变换和道路网格。巡检配置见 [scene_001 空地取证](docs/SCENE001_AIR_GROUND_EVIDENCE.md)。历史 `scene_002` Release 提供它自己的场景资产。

在有 Node.js 22+ 的环境中安装固定版本的工具。以下命令从项目根目录运行，Python 环境需提供 NumPy、Pillow 和 trimesh。将前两行替换为实际场景文件的绝对路径。

```bash
export TASK2_SCENE_INDEX=/path/to/scene_001/scene_index.json
scene_config=/path/to/scene_001/scene_config.json
toolchain="$(realpath -m ../runtime/atlas-render-toolchain)"
export ATLAS_BROWSER_SCENES="$(realpath -m ../runtime/atlas-browser-scenes)"
npm install --prefix "$toolchain" playcanvas@2.24.3 @playcanvas/splat-transform@3.12.0
scene_id="$(python -c 'import json,sys; print(json.load(open(sys.argv[1]))["scene_id"])' "$scene_config")"
python -m tools_v8.prepare_browser_scene "$scene_config" "$ATLAS_BROWSER_SCENES/$scene_id" \
  --engine "$toolchain/node_modules/playcanvas/build/playcanvas.min.mjs" \
  --cli "$toolchain/node_modules/@playcanvas/splat-transform/dist/cli.mjs"
```

在 Ubuntu 的 Isaac 服务端安装 C 编译器、`pkg-config`、`libavcodec-dev`、`libavutil-dev` 和支持 NVENC 的 NVIDIA 驱动，可构建可选编码组件。再按下文配置模型并启动控制台。

```bash
export ATLAS_VIEW_NVENC="$(realpath -m ../runtime/atlas-view-nvenc.so)"
bash tools_v8/build_view_nvenc.sh "$ATLAS_VIEW_NVENC"
bash tools_v8/start_console.sh --no-browser
curl -fsS "http://127.0.0.1:31880/browser-scene/$scene_id/manifest.json"
```

从本机 SSH 隧道访问时，用本机启用图形加速的浏览器打开控制台。运行仿真后检查「场景」状态是否显示 `webgpu` 或 `webgl2`，逐项验证滚轮缩放、拖动旋转、右键平移和「跟随所选」。开发机上的 Xvnc 桌面启动器使用兼容模式，浏览器本地渲染验收请用支持硬件加速的客户端。

## 从干净检出复现 scene_002 历史演示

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
