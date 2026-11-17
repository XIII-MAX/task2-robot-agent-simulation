# Clear core search Implementation Plan

> For agentic workers: use superpowers:executing-plans for inline implementation. 用户延续自主实施授权；按已有Windows源码镜像隔离实施，再部署到开发机现有feature分支。不改main、不推送。

**Goal:** 整个自动识别的清晰核心区参与空中搜索，模型选择邻近复核者，其他无人机持续搜索，保持真实空地紧耦合围控。
**Architecture:** 独立质量/场景准备模块＋CooperativeActor私有响应报价＋既有合同和原生物理守卫；UI汇总不分派动作。
**Tech Stack:** 现有Python/NumPy/SciPy/Isaac5.1/DeepSeek/HTML控制台与FFmpeg。
**Spec:** docs/superpowers/specs/2026-11-17-clear-core-search.md

## Global Constraints

不改变机器人或场景比例；不把未知地面填平；旧模式默认行为不变。仅新配置启用全域持续搜索。模型动作必须有本Actor凭据；连续锁定/合同接受/READY/COMMIT_ACK/OBS过期/换tracker/保持10s/误差0.35门槛全部保留。

## Review Focus

质量瓦片坐标须与世界坐标一致；凹形区外不统计为搜索区；远处分散出生须通过原生导入审计和飞行净空；收到报告不能冒充连续视觉锁定；迟到报价/模型响应不能导致所有无人机都集中；扩展只读统计不得成为中央分派器；主镜头须实际展示多个远处分区；UI不能因区域数增加而整页卡顿。

## Tasks and ledger

- [x] 1. 新增closed_loop_v8/clear_core.py与tools_v8/prepare_clear_core_search.py。tests_v8/test_clear_core.py先红后绿：瓦片阈值、凹形边界、坐标、采样分布与范围。复用已有全场安全飞行图和原生渲染，生成新场景/质量报告，不改旧资产。
- [x] 2. CooperativeActor/Models新增配置限定的approach_report与私有邻域响应候选；未参与无人机继续SearchState。tests_v8/test_clear_core_response.py先红后绿：无报告不前往、只用收到报价、需本机模型动作、远处复核不算锁定、非响应者持续搜索、合同接受优先、隔离者不占响应名额。完整旧回归保持。
- [x] 3. CooperationAdapter相机导演与探索相机配置；SearchAudit/运行器记录响应与全域指标。UI/导出器画出清晰核心瓦片边界、分离空地范围与阶段。原生预检必须重新绑定源码SHA。
- [x] 4. 独立原生预检、真实DeepSeek实跑、严格验收、Ubuntu实际UI及全域机位核查、原生实录导出。通过后推广新默认。提交后的源码快照、完整双份归档和交接以外部MANIFEST/LOCAL_VERIFIED及根交接记录作为最终收尾证明；私有API配置仍仅服务器受限保存。

Ruling: 全清晰区扩大为空中搜索范围，地面保留可靠连通支撑约束——现有全场地面安全格不足以证明整片工厂道路可通行，不能凭外观造地板；清晰核心区是可审计的统计估计。


## Execution ledger

Task1 geometry/quality functions and task2 response logic RED→GREEN verified. Actual preparation:27 source-density tiles, clear area223125.9585 square world units, outer bounds727.249×363.625,108 air sectors+12 ground, air starts span675×315, retainedGaussian 3-sigma clearance15.169. Ground remains existing575-cell connected support.

First native preflight001 PASSED:232.133sim/610.739wall, all five UAVs actually searched distant districts; U2/U3/U4 continued after report, U1/U5 model-authorized physical approach; all five native scout camera districts; G2 first discovery42.2, U1 lock96.6, U1→U5 takeover,10s/0.998 displacement,69720 guard checks/0violations. This is mock model/native physics, not DeepSeek evidence.

Independent executing-plans code review found two P2 cases: stale/missing bids made every UAV rank self as sole responder; acceptance allowed only one physical report responder. Added observed RED→GREEN regressions for t9 expired bids, partial initial view, one responder and one stationary responder. Private ranking now updates only from a complete fresh eligible UAV bid view, retains last candidates during interruption; quarantined candidates excluded. Permanent membership reconfiguration remains unverified. Verifier requires two distinct model-authorized physical approaches. Independent recheck: no new actionable findings. Full192 tests Windows191pass/1platformskip. Final camera looks inward across the core; seven source hashes bind runtime.

Final native preflight002 runs onGPU1, port31858, runs/clear_core_native_preflight_002. Console is being prewarmed to new scene using environment override; persisted default remains previous accepted wide scene until real acceptance. No new live model requests yet.


Final physical/live validation complete: platform_20261117T145951Z_6bf091, G2discovery44.2/U1lock106.0/U1→U5, finalG2/G3/G5,253.3sim/736.814wall,93provider responses/92received decisions/91successful protocol actions,46actual visits,76070guard checks/0violations. All five distant exploration/camera districts, U2/U3/U4 continue after report, model-authorized approaches U1/U3/U5; asynchronous private candidate views may temporarily overlap, no global hard cap was claimed. Source and configuration matched final preflight002. Full UI actual completed/sensors/replays and clear-core overview button validated. 150s native film decoded and visually checked; videoSHA256 50a913491ae2098fea9f430b1a468e7b1b22007c70bf01da37cf8c44b8351580. Final runtime model count92frozen/inference drained. Last UI-only label placement error found by actual QA, corrected and revalidated including map controls; no physical source changed.192tests, final source/persistence checks follow in operator manifest.
