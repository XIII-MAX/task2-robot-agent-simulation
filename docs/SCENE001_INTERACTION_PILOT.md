# scene_001 零件周转盒清障试点

在 ATLAS 场景列表选择「scene_001 · 零件周转盒清障试点」，再点击「启动真实 Agent」。试点使用现有的 001 重建、道路碰撞网格、五组空地编队和 H1 与 Franka 控制器。

## 作业顺序

1. U2 用原生相机识别疑似占道物，PhysX 射线关联到该物体的刚体路径并把观测发给 G2。
2. G2 到观察位，用两次独立近景识别和测距复核。只有空地观测指向同一注册物体，才会调度 H1 和 Franka。
3. H1 在等待线测距命中同一碰撞体，并向 Franka 授权。Franka 按实测姿态夹取，将刚体搬到固定回收区。
4. 仿真核验同一刚体的抬升、落点、速度和稳定时间。随后 H1 测距并通过，G2 连续两次复拍确认原通道已清空，巡检恢复。

## 资产和证据

参考 Real2Worlds2Real 的资产交付方式，场景索引固定 USD 资产、SHA-256、米制尺寸、物理参数来源和回收区坐标。零件盒外尺寸为 90 × 65 × 30 毫米，质量参考为 24 克。当前资产是按厂家公开参数创建的仿真模型，接触参数用于仿真，001 实地坐标比例仍待标定。现场多视角照片和尺度标定可用于下一版匹配真实资产。 [厂家规格](https://reallyusefulproducts.co.uk/germany/html/boxdetails.php) · [上游交付文档](https://github.com/real2worlds2real/real2worlds2real/blob/main/real2sim/docs/DELIVERY.md)

运行记录在各轮 `recording/` 下。原生图片保存在 `frames/`，刚体关联、模型回执、搬运前后坐标、回收区、稳定时间和恢复巡检事件保存在 `events.jsonl`。隔离验收工具如下。

```bash
python -m tools_v8.verify_interaction_pilot /path/placement-a/recording /path/placement-b/recording /path/empty/recording
```

复现时用 `tools_v8.prepare_interaction_pilot` 从已部署的 001 巡检索引生成新目录。用 `--offset` 在校验范围内改变初始位置，用 `--clear-lane` 生成空通道对照。
