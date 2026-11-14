# CrossFly 场景画质修复与离线验收

2026-11-14。当前展示候选切换为 CrossFly `yingzhouyuan`。这是配套 3DGS 与 Mesh 的庭院扫描，具体地理位置未核实。此次只做离线资产准备、原生渲染和物理检查；模型请求为 0，控制台与 Agent 保持停机。

## 诊断与处理

原 scene_002 的同机位原始高斯近景已明显模糊；旧约 0.8 米网格的顶点颜色又丢失了纹理。单纯提高视频分辨率不能恢复源数据中缺少的细节。原数据与旧配置保留，诊断图位于服务器 `runs/crossfly_quality_audit/scene002_original/` 和 `scene002_processed/`。

核对 ModelScope 官方清单后，两份公开 CrossFly PLY 都只有 SH0。此前交接记录中的 SH3 描述不准确。当前 Isaac Sim 5.1/NuRec 环境直接读取紧凑 SH0 导出会出现全灰画面；将高阶 SH 系数补零到 SH3 存储布局后，原生建筑纹理正常显示。补零保持源位置、旋转、尺度、透明度、DC 颜色和已有系数不变，并未生成细节或把 SH0 变成更高质量的观测。

`yingzhouyuan` 原始 13,860,573 个高斯的全量兼容资产用于原生质量检查与地面纹理采样。混合展示仅替换与地面支持重叠的 1,764,655 个高斯，保留其余 12,095,918 个；没有按活动区半径裁掉外围。原始 Mesh 的 402,586 个三角形全部保留：10,010 个地面三角形同时用于显示与碰撞，其余用于障碍碰撞，建筑和植被外观保留高斯。

地面采用 4096×4096 UV 纹理，由完整原生高斯的 64 个透视视图按真实地面三维坐标投影烘焙。早期四近邻 DC 颜色纹理仍保留为诊断备份，不再作为当前显示纹理。正交烘焙试验未通过，没有采用其结果。自动总览比较 36 个方向的原始 Mesh 遮挡与画幅范围，选取覆盖活动区、减少树冠遮挡的机位；Mesh 可见性不能保证重建漂浮高斯完全无挡。

## 尺度与物理检查

沿用配套扫描坐标的单位变换，机器人 USD 根缩放为 1；没有继承 scene_001/002 的倍率。源坐标暂按米解释，数据中未发现足以证明实测米制标定的资料，因此 `metric_calibrated=false`。配套 Mesh 解决视觉与碰撞坐标对齐，不等于独立证明绝对尺度。

自动依据地表、障碍与高斯机身净空选出生点和路径，未知地表不补成可走平面。保留 5 台 Carter 和 5 台 Crazyflie 实体，未放大无人机以便总览可见。当前保守可用区域约 117.31 平方米（假定源单位为米）；不声称全扫描范围都可通行。

22 秒离线物理检查通过：

- 10 台均有实际 XY 位移，范围 2.764～4.455 米；使用轮控/机体力，运动期间不写位姿。
- 地表检查 6,680 次、违规 0；剩余高斯机身净空违规 0。
- 相对共用 Mesh 的接地偏差 −1.95～+1.46 厘米；这不是相对真实地面的测量精度。
- 同类最小间距：地面 2.032 米、空中 1.940 米。
- 最终纹理/机位画廊验证 10 个实体，切换相机前后位置完全不变，模型请求 0。运动检查先于最终纹理烘焙，后续只更改纹理和相机，没有改变碰撞与路径几何。

这是物理与渲染验收，不是 Agent 决策任务验收。91 项回归覆盖 SH 补零保真、三角面高度/孔洞、UV 资产校验及相机取景等。

## 资产和复现

原始数据目录：`/home/dataset-assist-0/datasets/CrossFly/`。官方 SHA256 核对记录见 `results/crossfly_quality/asset_audit.json`。

当前派生资产目录：`/home/dataset-assist-0/datasets/derived/crossfly_yingzhouyuan_v1/`，索引为 `scene_index.json`，包含资产 SHA256。`config/platform.json` 指向此索引，作为将来获准恢复后的默认场景。`TASK2_SCENE_INDEX` 仍可覆盖默认值。没有运行启动脚本、没有更改私有模型配置。

在开发机项目目录中，完整准备命令如下；目标目录必须是新的空目录，保留原始文件不变：

```bash
/home/batchcom/miniconda3/envs/env_isaaclab/bin/python -u -m tools_v8.prepare_crossfly_scene \
  --dataset /home/dataset-assist-0/datasets/CrossFly \
  --scene yingzhouyuan --texture-size 4096 \
  --output /home/dataset-assist-0/datasets/derived/crossfly_yingzhouyuan_new
```

该流水线自动完成原始地面分离、兼容导出、原生纹理烘焙、十机器人布局、相机选择及资产清单。当前 v1 由同一组步骤分阶段执行并逐项验收；整条新目录命令尚未重复执行。导出使用现有 `/home/dataset-assist-0/runtime/nurec-export/bin/python` 和 `/home/dataset-assist-0/tools/3dgrut`，烘焙使用 Isaac 环境；自动机位检查需要 trimesh/rtree。

离线物理检查（不会请求模型）：

```bash
/home/batchcom/miniconda3/envs/env_isaaclab/bin/python -u -m tools_v8.full_fleet_smoke \
  --config /home/dataset-assist-0/datasets/derived/crossfly_yingzhouyuan_v1/scene_config.json \
  --output runs/crossfly_smoke_new --seconds 22
```

画廊工具：`tools_v8.capture_crossfly_gallery`，使用相同 `--config` 和新的 `--output`。完整运行证据在 `runs/crossfly_quality_audit/`，小型 JSON 验收副本在 `results/crossfly_quality/`。

## 仍存在的限制

庭院、立面和支持视角的细节明显改善，但高位屋顶、扫描边缘仍有孔洞、漂浮点和拉伸。仅有发布的 PLY 与 Mesh，无法重建未拍到的纹理；没有 PSNR/SSIM 真值评估。地面烘焙是源 RGB 的投影，固定了该层的视角相关外观，不能等同于原始照片纹理。外圈高斯也不等于密闭的物理体积。

原始项目与数据来源：[CrossFly 项目页](https://bozhistudying233.github.io/CrossFly/)、[公开数据目录](https://www.modelscope.cn/datasets/bozhi233/CrossFly/tree/master)、[论文](https://arxiv.org/html/2610.18381v1)。兼容导出基于 [NVIDIA 3DGRUT 官方导出工具](https://github.com/nv-tlabs/3dgrut/blob/main/threedgrut/export/README.md)。
