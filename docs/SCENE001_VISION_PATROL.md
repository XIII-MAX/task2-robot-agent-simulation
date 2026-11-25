# scene_001 空地巡检与视觉清障

沿用五组空地机器人、可通行道路网格和清晰核心区巡检分区。G2 完成空地交接并累计到访三个巡检点后，前往经过导航和支撑面筛查的东侧通道观察位。其余九台继续按自己的路线巡检，经过清障工位附近的地面车按安全规则让行。

视觉服务接收 G2 的 Isaac Sim 原生相机 RGB。两次模型识别必须经 PhysX 射线关联到同一碰撞体，才按物体位置、路面和抓取范围计算 H1 入口及 Franka 底座。H1 复检并授权后，Franka 才搬移同一碰撞体。移除后由 H1 复扫、G2 复拍确认。持续模式下原巡检队继续分区巡检，H1 在已验证的通道范围内加入巡检。

演示物体由仿真投放，模型请求不包含其坐标和碰撞体标签。视觉识别覆盖指定通道的相机视域。其他机器人仍基于各自状态、可达分区和邻域消息作巡检决定。点云尺度沿用原场景的类别估计，尚无现场实测绝对尺度。

## 准备与验证

在开发机上执行，原始巡检配置和 PLY 保留。

~~~bash
python -m tools_v8.prepare_maintenance_assets /home/dataset-assist-0/assets/maintenance_isaac_5_1
python -m tools_v8.prepare_vision_lane \
  --source /home/dataset-assist-0/datasets/derived/scene001_wide_patrol/mission/scene_index.json \
  --output /home/dataset-assist-0/datasets/derived/scene001_wide_patrol/vision_patrol_nov25
~~~

新目录可以接入控制台默认场景。未指定运行时限时进入持续巡检，完成清障并复巡后停止验证任务，再用以下命令检查同一物体、模型回执、原始图片哈希和各机器人实际到位记录。

~~~bash
python -m tools_v8.verify_atlas_run /path/to/run/recording
~~~

用 `--clear-lane` 构建同工位的空通道对照，可检查无障碍时不会触发 H1 和 Franka 入场。

## 生成式画质实验

执行 `bash tools_v8/run_blur_lab.sh /path/to/new/experiment scene_001` 可复跑。三处局部场景各运行三个 GSFix3D 随机种子，固定几何，将外观回写到候选 3DGS PLY。四组留出的相邻视角在回写后重投影误差均上升。候选只用于实验，正式场景和 Agent 的相机证据使用原始重建。实验产物保存在 `/home/dataset-assist-0/3dgs_blur_lab/results/scene001_roi_nov25`。
