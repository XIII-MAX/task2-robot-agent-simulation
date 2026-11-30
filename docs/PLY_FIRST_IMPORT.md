# PLY 首次导入

在 30914 的 ATLAS 桌面页面，点击场景选择框旁边的「导入 PLY」。选择二进制小端格式的 3D Gaussian PLY，填写场景名称，然后点击「上传并验收」。场景缺乏可靠的自动尺度参考时，可同时上传同一场景的尺度证据 JSON。

单个 PLY 文件最大 4 GiB。上传完成后可以关闭窗口，验收会在后台继续。再次打开窗口可以查看当前阶段、验收结果或错误。通过后点击「选用场景」，也可直接从场景列表选择。30914 的采集和物理验收使用第二张显卡。

## 命令行入口

在 30914 项目目录运行以下命令。首次导入会重建显示资产、地面、静态障碍和导航图，在 PhysX 中抽样测距并落下测试刚体。验收通过后，索引记录源 PLY、显示和物理资产的 SHA-256，并加入桌面控制台的场景列表。

```bash
/home/batchcom/miniconda3/envs/env_isaaclab/bin/python -m tools_v8.import_ply_scene \
  --source-ply /path/to/source.ply \
  --scene-id new_scene \
  --label '新场景' \
  --output /home/dataset-assist-0/runtime/new_scene
```

开发机空闲的第二张卡可通过 `--physics-gpu 1` 用于物理验收。若已用同一 PLY 生成场景资产，可传入 `--prepared-index`，复用那些资产并重新执行物理验收。尺度证据不足时，可补充 `--scale-evidence` 所需的同场景尺度资料，再重试导入。具体失败原因见输出目录下的验收日志；全场预处理在缓存工作目录记录各阶段日志。

验收覆盖静态碰撞、地面接触和可导航区域。动态交互按物体另行建模并验收。遮挡、稀疏点云和实地未标定比例仍会限制碰撞与物理仿真的精度。
