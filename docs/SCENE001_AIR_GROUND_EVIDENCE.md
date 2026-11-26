# scene_001 空地互补巡检与取证

scene_001 沿用五组自主空地巡检。东侧通道由 U2 先从高空观察。U2 的视觉模型返回候选框，标定射线负责关联物体。线索通过现有邻域路由送到配对的 G2。G2 到观察位拿自己的原生 RGB 和测距复核，匹配同一物体后，交给 H1 与 Franka 依次处置。

空中结果不明确时，G2 可以独立巡查。收到的空中线索若与地面测距不匹配，系统会记录冲突并暂停派发。实验障碍由仿真投放，模型接收相机画面和任务描述。

右侧感知栏的「空地同帧取证」显示同一仿真步拍到的两张画面。录像保存各自的相机参数、位姿、RGB 文件哈希和 PhysX LiDAR 扫描。同一事件另外关联 U2 首次识别的画面和模型回执、G2 复核回执及收到的邻域消息 ID。

「估计可见探针」按两类机器人的相机视锥和 PhysX 遮挡采样。计数采用可定位高度的巡检点，记录到点数量时仍以真实抵达为准。探针计数无法代表完整像素覆盖或室内重建质量。

## 同条件对照

从 scene_001 全域巡检的基础索引准备两变体，固定相同的障碍种子。所用原始 PLY、路面网格和初始机器人保持一致。

~~~bash
python -m tools_v8.prepare_vision_lane --source /path/to/base/scene_index.json \
  --output /path/to/new/baseline --fixture-seed 42
python -m tools_v8.prepare_vision_lane --source /path/to/base/scene_index.json \
  --output /path/to/new/shared --fixture-seed 42 --air-ground
~~~

用真实模型运行两份索引，复验清障并开始继续巡检后停止验证任务。用下面的命令检查共同仿真时刻的覆盖和处置结果，同时校验空地消息、模型回执、同一物体和证据哈希。

~~~bash
python -m tools_v8.evaluate_paired_vision /path/to/baseline/recording \
  /path/to/shared/recording --require-shared
~~~
