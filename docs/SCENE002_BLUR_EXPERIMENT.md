# scene_002 局部模糊实验记录（2026-11-15）

亮色控制台与同页滚动已先完成并部署，界面提交 `61cdc34`。随后依据用户提供的《3DGS局部模糊区域修复_世界模型与几何优化_可复现实验说明》开展 P0/E0/E3，实际完成公开模型推理、局部三维外观回写、保存 PLY 的独立重载和相邻视角检查。

**结论：这次生成先验试验没有通过默认场景替换门槛。** 庭院增加了对比度和饱和度，严重模糊的近地/北部视角仍没有可靠细节；三维回写大部分体现为颜色变化。四组相邻视角的合成重投影误差中三组变差。实验产物已保留，生产默认仍为原来的 `scene002_paired_v2`，碰撞体、尺度、机器人配置和私有模型配置均未修改。

## 数据与方法边界

当前只有原始 PLY，没有真实采集图像、原始训练相机、优化器状态或米制真值。七个相机是预先设计的虚拟视角，不能称为原训练/真实保留测试视角。E1 位姿重估和 E2 AbsGS 保真重训缺少输入，未运行；没有伪造原图、深度 GT 或 PSNR/SSIM/LPIPS 准确率。

E3 采用 [GSFix3D 官方项目](https://github.com/GSFix3D/GSFix3D) 的单条件 `MarigoldGSFixerPipeline` 和 [gsfixer-base 公开权重](https://huggingface.co/goldoak1421/gsfixer-base)。这是文档中的生成先验路线，没有训练机器人动力学世界模型，也没有复现另一项 ICML GSFixer 视频模型。由于没有真实场景训练集，未进行官方场景微调/完整 Refine 复现；后续回写是本项目的受限外观蒸馏变体。

| 项目 | 实际使用 |
|---|---|
| 原始 PLY | `/home/dataset-assist-0/datasets/incoming/ply_scenes/scene_002/scene_002_citygaussian.ply` |
| 原始 SHA256 | `9f66cf38188e0a24a9cbbe47becc63153e216cf19dac1ef20fca374189425e59` |
| 规模 | 4,000,000 高斯，SH3 |
| 对齐 | 沿用 scale=93.8617 的已有 Sim(3)，绝对米制仍未验证 |
| 官方代码 | 获取 main 源码归档时核对的 HEAD：`6c8ac95c0eba448e4002461b7c96966d1acd4c04` |
| 权重固定版本 | `10da3bf12c1c299d559a85572601f17054dd4d2a` |
| 环境 | Python 3.11.14，torch 2.7.0+cu128；diffusers 0.35.1，gsplat 1.5.3 |
| 隔离目录 | `/home/dataset-assist-0/3dgs_blur_lab`，GPU1；生产查看器 GPU0 |

下载文件均核对固定清单：LFS SHA256 或普通文件 Git blob SHA1。首次下载的 Hub/Xet 未完成缓存含预分配零块，已被 SHA 校验拒绝；重新取得有效内容后才运行推理。下载器不再以该类缓存的文件长度推断有效前缀。权重和编译器均放在实验目录，没有修改基础 Isaac Python、驱动或系统 CUDA。

## E0：原始与混合场景对照

分辨率768×512，固定内参/外参，七个视角：`courtyard_a/b/c`、`ground_a/b`、`north_a/b`。三个 a 视角用于生成和回写，其他四个仅用于相邻视角检查。完整相机、源坐标 OpenCV w2c、对齐信息在 `results/E0_native/manifest.json`。

1. 原始 NuRec/USDZ 在 Isaac 中渲染，隐藏混合显示网格。
2. 现有混合高斯+局部显示/碰撞网格在相同相机下渲染。
3. 用独立 gsplat 渲染未改动的完整原始 PLY。

观察：原始资产在 Isaac 与 gsplat 的近地/北部视角均有大面积涂抹，不能仅归因于控制台。混合网格还会遮盖庭院部分纹理。独立渲染器与 NuRec 的构图/主要结构可对齐，但色调存在差异：高 alpha 区域 RGB MAE 约0.109～0.160，不能声称光度完全对齐。缺少原照片，无法进一步确定采集、训练位姿、欠观测等因素分别占比。

## E3：实际生成与三维回写

第一轮20步/512长边的探索推理产生9张结果，官方管线提示步数偏多；记录保留于 `results/E3_gsfixer_v2`。随后按模型配置默认4步/768长边重跑，每个区域种子0/1/2，共9张，作为本次回写条件。没有根据单张更锐利的图片挑选种子，固定使用种子0，另外两张计算随机种子间波动。

默认轮推理总墙钟6.062秒（含管线加载），峰值 PyTorch 显存3.323GiB；不包含模型下载、CUDA编译或生产仿真启动。生成图和原图的 Laplacian 方差仅作辅助清晰度记录，不是还原准确率。

局部回写：三个预定义世界坐标盒内共50,260个高斯，仅优化 DC 颜色。Adam lr=0.025，60步，三视角轮流；损失为生成目标的加权 L1 + 0.5×原始合成图锚定 L1 + 0.02×颜色增量正则，增量限制±0.5。掩码使用局部高斯贡献与种子间标准差衰减；这种波动权重是实验启发式，不能视为真实性置信度。没有真实照片锚定。

回写墙钟11.226秒、峰值 PyTorch 显存3.142GiB。固定几何意味着它不能通过增加/分裂高斯恢复全部丢失结构。

## 保存产物及独立复核

候选文件：

```text
/home/dataset-assist-0/3dgs_blur_lab/results/E3_distilled/scene002_generated_appearance_UNVERIFIED.ply
```

992,001,532字节，SHA256 `add24704e7c8254350ad60ac94da61c9a0e714861e919707d06e9a98fd5750bd`。这是实际三维高斯参数文件，不是处理后的截图。

重新从磁盘读取候选 PLY，并对全部字段比较：只有 `f_dc_0/1/2` 有变化，坐标、尺度、四元数、透明度、法线及高阶 SH 均精确相同，ROI 外 DC 不变。几何字段 SHA256 前后均为 `983d41e87186b351b9b29020932e558f6f6dfaa4135a700406cc77f094498997`。七个重新加载渲染与优化结束时渲染的量化 RGB 最大差异均为0。

相邻视角检查采用同一 PLY 的合成期望深度进行最近像素前向重投影；筛选 alpha>0.99、相对深度误差<2%。指标反映内部一致性，不能替代真实 RGB/深度精度，低纹理平滑也可能得到低误差。

| 视角对 | 有效匹配像素 | 原始 L1 | 候选 L1 | 变化 |
|---|---:|---:|---:|---|
| courtyard_a→b | 278,820 | 0.01407 | 0.01524 | 变差 |
| courtyard_a→c | 276,939 | 0.01269 | 0.01385 | 变差 |
| ground_a→b | 2,467 | 0.03361 | 0.03662 | 变差，覆盖很少 |
| north_a→b | 17,903 | 0.02217 | 0.02154 | 略降 |

人工复核三个区域及相邻视角：庭院主要改变颜色，近地仍涂抹，北部仍存在条带。未达到可信的视觉/三维改善门槛，**未提升为生产默认**。没有新增生成几何，未改碰撞网格；也不声称此候选已经通过新导航任务验收。

产物目录（均在实验根目录下）：

```text
results/E0_native/{raw_native,hybrid_native,manifest.json}
results/E0_gsplat_v2/                  # 完整原始 PLY 独立基线
results/E3_gsfixer_default/            # 9张生成图、种子波动、推理清单
results/E3_distilled/                 # 候选PLY、优化记录、7视角
results/E3_reloaded/                  # 磁盘重载RGB/alpha/合成期望深度
results/E3_acceptance/{acceptance.json,comparison.png,adjacent_views.png,seeds.png}
```

## 复现

环境使用已有 `env_isaaclab` 创建 `--system-site-packages` 的独立 venv，然后仅在 venv 中安装 `requirements-blur-lab.txt`。gsplat CUDA JIT 使用实验目录独立 CUDA12.8.1 编译器（nvcc12.8.93），不是生产 Isaac 的编译扩展：

```bash
LAB=/home/dataset-assist-0/3dgs_blur_lab
/home/batchcom/miniconda3/envs/env_isaaclab/bin/python -m venv --system-site-packages "$LAB/env"
"$LAB/env/bin/python" -m pip install -r requirements-blur-lab.txt
/home/batchcom/miniconda3/bin/conda create --prefix "$LAB/cuda" \
  --override-channels -c nvidia/label/cuda-12.8.1 -c conda-forge cuda-nvcc cuda-cudart-dev -y
```

已有环境不需要重装。官方源码放在 `$LAB/third_party/GSFix3D-main`，应固定到上表代码版本；权重清单在仓库 `config/gsfixer_model_tree.json`，包含官方文件大小与哈希，下载器固定模型版本。网络需要时可使用白名单镜像，内容仍须通过官方哈希校验。

在 Ubuntu 项目目录执行以下脚本，可用新的结果目录复现全链路；会读取现有源资产并在 GPU1 上建立独立 Isaac 进程，没有启动 Agent 或调用 DeepSeek：

```bash
cd /home/dataset-assist-0/task2-real-demo
GSFIXER_ENDPOINT=https://hf-mirror.com bash tools_v8/run_blur_lab.sh
```

脚本拒绝覆盖已有结果，不修改生产配置；首次编译/下载可能很慢。最终审阅图为 `E3_acceptance/comparison.png`（原始、生成图、三维回写）、`adjacent_views.png` 和 `seeds.png`。完整链路各阶段已分别实跑，脚本仅作同参数串联并通过语法检查，未为验证脚本重复创建第二套大文件。

继续改善的依据：优先获得真实多视角图像/位姿，才能运行保真重训、AbsGS 与真实保留视角评估。对当前 PLY 的生成式探索可以继续，但这次结果不足以证明丢失的结构已被恢复。
