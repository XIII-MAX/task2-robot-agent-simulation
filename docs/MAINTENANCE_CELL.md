# 人形与机械臂协作清障

开发机 ATLAS 首页的「空地联合 · 清障与围控」进入 scene_002 厂区任务。也可直接打开 `http://127.0.0.1:31880/maintenance`。页面可选择「清障与联合围控」或「双机器人清障」，支持现场相机、Agent 通信和按仿真时刻同步的实录回放。

## 同一任务中的空地协同

联合任务在一个 Isaac Sim 舞台里运行 5 架 Crazyflie、5 辆 Carter、Unitree H1 和 Franka Panda，共 12 个有各自 Agent 的实体。U2–U5 与 G4–G5 执行辅助巡检，主要协作链如下。

1. U1 从搜索带出发，经 PhysX 下视测距发现移动载荷，向 G1/G2/G3 发出锁定报告。后续阶段持续核验 U1 的原生测距新鲜度。
2. G1 接近观察位，用本机测距命中通行带的障碍后停下，发送实测堵塞信息给 H1 与 M1。清障前的车身位置有独立闸门检查。
3. H1 收到 G1 的堵塞信息后步行复核，再让 Franka 抓起障碍并放到回收位。H1 复扫、步行通过并测得自身已到安全区后，给三辆车发出到达确认。U1 续报锁定，G1 在原线外复扫通行带，三辆车随后各自授权进场。
4. G1 驶过原阻塞点，三辆车从各自位置完成包围。验收器使用 PhysX 实际位置检查目标是否一直在三个实体的三角形内，连续保持 10 秒并确认载荷实际移动。U1 的下视相机和主现场画面由同一仿真时刻生成。

在预检命令加上 `--joint-factory` 可执行该任务的原生物理预检。真实模型执行时使用独立 Agent 回执，并记录 `joint_gate_open`、`joint_gate_crossed`、`joint_containment_complete`，供核对顺序和完成条件。

## 双机器人清障任务

1. H1 的 Agent 授权首段巡检后，Unitree H1 用官方平地策略驱动双腿接近等待线，用 PhysX 虚拟测距发现挡在通行带内的动态物体。H1 Agent 向机械臂报告读数，并保持在等待线后。
2. Franka Panda Agent 接收 H1 消息后调用抓放技能。RMPflow 使用本次观测的抓取坐标控制臂关节，平行夹爪通过碰撞和摩擦抓取物体，放至绿色回收位。验收检查实际抬升、落点、速度和连续稳定时间。
3. Franka 向 H1 回报释放。H1 测距复查后才进入原阻塞区域，在通行带内行走至出口线。实际到达、保持直立和走过原阻塞点共同构成通行证据。

两台机器人复用统一模型配置，各自拥有模型客户端和对端消息收件箱。物理技能只在本角色收到相关证据并授权后运行。任务阶段由确定性状态机约束。H1 当前使用足式巡检与通行验证能力，环境操作由 Franka 执行。清障任务与空地围控任务共用 scene_002 的 NuRec 重建资产和可见道路碰撞网格，分别运行在独立仿真任务中。

厂区清障位置通过道路支撑、净空和地面高差筛选，使用同一源网格承载 H1、Franka 和障碍。任务启动时用 PhysX 向道路发射约束采样射线，命中并核验原生道路网格后才可起步。仿真局部坐标原点、地面高差、资产摘要和射线命中保存在运行记录中。scene_002 绝对米制仍为估计值。

步行巡检、夹取清障和横穿复核的授权分别写入 `maintenance_skill_authorized`，其中包含动作拥有者和对应模型回执。

尺寸复核采用实际合成 USD 舞台。舞台为 Z 向上、1 单位等于 1 米，两个机器人根缩放均为 1。H1 的资产包围盒高 1.806 米，大小腿关节间距各 0.400 米。Franka 的三个主要关节偏置长度为 0.333、0.316 和 0.384 米。H1 使用官方的简化碰撞变体，供当前步态和通行验证使用。

## 运行和留档

```bash
cd /home/dataset-assist-0/task2-real-demo
PY=/home/batchcom/miniconda3/envs/env_isaaclab/bin/python
ASSETS=/home/dataset-assist-0/assets/maintenance_isaac_5_1

# 可选，在开发机缓存本任务所需的官方公开资产。
$PY -m tools_v8.prepare_maintenance_assets "$ASSETS"

# 显式预检不调用模型。输出目录须为新目录。
INDEX=$($PY -c 'import json; print(json.load(open("config/platform.json"))["scene_index"])')
$PY -m tools_v8.run_maintenance_live --mode preflight --gpu 1 --factory-scene-index "$INDEX" \
  --output runs/maintenance/local_preflight
```

已完成本地资产缓存时，可用 `--asset-root "$ASSETS"` 指定目录，或通过控制台进程继承的 `TASK2_MAINTENANCE_ASSETS` 环境变量统一设置。

生产入口由 ATLAS 使用 `--mode live` 启动，从现有模型配置分别解析 H1 与 M1 的 profile。可在统一配置的 `agents` 映射独立设置两台机器人的模型。现场日志、真实回执、测距与关节阶段事件、JPEG 序列和摘要保存在开发机的 `runs/maintenance/<run_id>/`，重启控制台后仍可读取。
