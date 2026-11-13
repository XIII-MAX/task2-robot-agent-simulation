# scene_002：全场景处理与十机器人

> 历史记录：本页23.44倍率已被用户反馈和本场景车辆测量否决。当前入口与新倍率93.86见`SCENE002_SCALE_ALIGNMENT.md`；旧版控制/模型测试不再作为比例正确的证据。

本轮使用用户指定的另一份CityGaussian PLY，仅有PLY，没有原始图像、COLMAP或Mesh。源文件400万高斯点，SHA256为`9f66cf38188e0a24a9cbbe47becc63153e216cf19dac1ef20fca374189425e59`。旧scene_001及所有中间验证保留。

## 自动流程与当前入口

`tools_v8.prepare_full_scene`串联原始NuRec转换、自动坐标系、完整分块、虚拟双目采集、几何分析、尺度先验、全局融合、共享地表、高斯地面替换、机身净空、十机器人及互相分隔的巡检路线。未知区域不填平。缓存包含源PLY、视觉输入、算法、权重和输出资产指纹；重复运行校验缓存，不再要求人工选择倍率。

当前服务器索引：`/home/dataset-assist-0/datasets/derived/scene002_automatic/scene_index.json`。运行时读取其中的`scene_config`，不使用旧C版人工地板。

```bash
cd /home/dataset-assist-0/task2-real-demo
PY=/home/batchcom/miniconda3/envs/env_isaaclab/bin/python

# 运行已有场景；配置文件包含统一的base_url、model、密钥引用等
$PY -m tools_v8.launch_demo \
  --scene-index /home/dataset-assist-0/datasets/derived/scene002_automatic/scene_index.json \
  --llm-config config/llm.local.json --mode live --seconds 120 \
  --output runs/scene002_live_new

# 新PLY的完整准备入口；可省略--visual，由工具从PLY转换
$PY -m tools_v8.prepare_full_scene \
  --source-ply /path/to/new_scene.ply --scene-id new_scene \
  --output /path/to/derived/new_scene --robots 10 \
  --metric-model /home/dataset-assist-0/runtime/scene-tools/depth_metric_outdoor \
  --reference-index /home/dataset-assist-0/datasets/derived/scene001_automatic/scene_index.json
```

所有分块保留，不只保留最大连通分量。scene_002共90块，90/90完成采集与分析；89块有被接受的地面拟合，`+002_+005`因道路观测不足拒绝地面拟合，其高斯视觉及已知障碍观测保留。完整分块处理不等于全区域可行走。

## 几何、比例及净空

地表采用显示/碰撞共用的三角网格。建筑和植被保留高斯视觉，碰撞使用保守柱状代理；不能称为完整精确建筑Mesh。仅在两视图已观测、无障碍、距已支持地表不超过0.4米且高差小于0.35米的区域补小接缝，新增约267平方米；未知区域填充为0。

约5,226平方米有共享地表。最初只检查地面支撑时，有些出生点落在稀疏外围，或被保留的高斯残影遮挡。当前进一步按较密集的源观测选择出生点，并从**剩余可见高斯**的旋转各向异性3σ支撑检测距地面0.18～0.95米机身带，规划时再留足机器人足迹。地图中剩余约133平方米保守AGV可行走区域，其中约72平方米满足出生点密度条件。该保守范围与全场景地图分别报告，不能宣称整个厂区都已开放物理导航。

原始PLY保留。视觉派生版保留约193万高斯点，清理低透明度、极端支撑、自动范围之外的漂浮点，并只替换与共享地表重叠的高斯。没有把整片厂房从场景中裁掉。清理仍有视角缺口，尤其地面近景；仅有航拍式高斯PLY，无法恢复未采集的立面或地面纹理。

scene_002未识别到可用车辆标尺。尺度来自[Depth Anything V2官方室外度量模型](https://huggingface.co/depth-anything/Depth-Anything-V2-Metric-Outdoor-Small-hf)，使用scene_001独立车辆语义先验校正后的**跨场景启发式估计**，倍率约23.44，采用±60%的宽不确定范围。原始模型预测约4.43未经校正，未直接采用。此估计不构成真实米制标定，也没有通过实测验证；面积和距离随这一估计变化。权重SHA256与每个视图/校正对象记录在`scale_evidence.json`。

## 十机器人与模型

5台Carter与5台Crazyflie均为独立物理实体、独立Agent上下文。地面使用轮关节速度，无人机使用推力/力矩闭环；运动中不写根位姿。对密集机器人，自动生成保留间距的Voronoi巡检区域，并让原生导航执行已验证路线；邻域任务操作仍经过能力、距离和动作状态检查。

第一轮分散出生的85秒实体运动测试全部通过；后续近景发现稀疏区域与高斯遮挡，进一步收紧出生/路线筛选。密集运行曾出现让行后阻塞，已通过分区巡检修正。原始诊断记录保留，不把失败动作算作成功。

当前DeepSeek网关在1600 token响应预算下的截断已通过原失败观测独立复现；私有配置仅把响应预算提升到4096、超时提升到90秒，服务地址、模型和密钥保留。DeepSeek/Kimi/兼容服务继续用同一JSON配置管理。日志记录安全错误类别，不记录供应商错误正文或密钥。

最终实测数据见`results/scene002_full/verification.json`与`summary.json`。`capture_fleet_gallery`的十实体近景属于独立的静态出生检查，不冒充模型任务录像。演示视频只组合对应同一任务运行的真实RGB、位置及动作反馈，未用精灵重建运动。

## 最终验收（2026-11-13）

运行：`runs/scene002_deepseek_ten_03`，监督启动器及严格录像验收器均通过。

| 项目 | 结果 |
|---|---|
| 实体与独立模型会话 | 5 Carter + 5 Crazyflie，全部实际移动 |
| 真实模型响应 / 动作 | 56 / 21，全部动作成功 |
| 邻域实际投递 | 148 |
| 决策错误 / 动作拒绝 | 0 / 0 |
| 地表检查 / 异常 | 11,840 / 0 |
| 高斯机身净空守卫 | 已启用，异常0 |
| 相对共用Mesh接地偏差 | −1.62～+1.46厘米，不是实测地面误差 |
| 最小同类机器人间距 | 地面3.209米，空中3.184米 |
| 实际累计运动 | 每台约1.85～5.66米 |
| 录像 | 588帧原始采样，39.2秒，1920×1080，30fps |
| 回归 | 本地及服务器72/72 |

本地视频：`D:\Dsh\works\scene002_full_ten_deepseek.mp4`，SHA256 `7214B711681C4F8C01C388B55D1AB409E8DDFD13D4AC0D214CB39456C59C6AEB`。十实体检查图：`D:\Dsh\works\scene002_full_ten_robots.jpg`。严格验收还核对了全部录像帧中的十个ID、实际位移、对应图像文件以及记录中不包含配置密钥。

本轮完成全索引处理与十实体模型闭环；仍不等于完整高保真物理场景。当前机器人只进入通过观测密度、地表与高斯机身净空筛选的区域。外围未知地形、立面及高斯近景缺口需要更完整的重建输入才能进一步放开，尺度也仍然是宽不确定范围的估计。
