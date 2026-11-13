import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import zipfile

from closed_loop_v2.common import write_json

ROOT = Path(__file__).resolve().parents[1]


def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        while chunk := f.read(4 * 1024 * 1024):
            h.update(chunk)
    return h.hexdigest()


def main(run_dir, video, output):
    run = Path(run_dir).resolve()
    video = Path(video).resolve()
    summary = json.loads((run / "summary.json").read_text())
    validation = json.loads((run / "validation.json").read_text())
    if not summary.get("completed") or not validation["all_checks_passed"]:
        raise RuntimeError("formal validation has not passed")
    online = json.loads((run / "online_validation.json").read_text())
    if not online["all_checks_passed"]:
        raise RuntimeError("online validation has not passed")
    queries = json.loads((run / "search_queries.json").read_text())
    discovery = json.loads((run / "discovery_query.json").read_text())
    records = json.loads((run / "final_agents.json").read_text())[summary["coordinator"]]["task_records"]
    model_calls = 0
    for path in run.glob("[GU][0-9].jsonl"):
        model_calls += sum('"status":"success"' in line and '"llm_decision"' in line for line in path.read_text().splitlines())
    rows = [["metric", "value"], ["scene", "single_block_120m"], ["device_agents", 4],
            ["ground_agents", 2], ["aerial_agents", 2], ["people_rescued", summary["completed_objects"]],
            ["tasks_completed", len(records)], ["ticks", summary["ticks"]], ["real_kimi_decisions", model_calls],
            ["initial_object_query_results", queries[1]["result_count"]], ["discovery_query_results", discovery["result_count"]],
            ["aerial_motion_model", "kinematic_no_rotor_dynamics"], ["target_perception", "local_range_los_ground_truth_with_rgb"],
            ["statistical_scope", "single_seed_mechanism_validation"]]
    with (run / "结果总表.csv").open("w", newline="", encoding="utf-8-sig") as f:
        csv.writer(f).writerows(rows)
    task_lines = "\n".join(f"| {t['id']} | {t['action']} | {t.get('completion_agent', '—')} | {t.get('completed_tick', '—')} | {t['status']} |" for t in records)
    report = f"""# 智联网小场景协同搜救验证报告

## 结论

在 120 米局部街区内，2 个地面 Agent 与 2 个空中 Agent 完成了 1 名人员的搜索、核验和救援。共 {len(records)} 项任务，{summary['ticks']} 个仿真节拍，{model_calls} 次真实 Kimi Code CLI 决策。独立验证 {len(validation['checks'])} 项检查全部通过。

开局人员查询为 0 条，说明系统没有直接把全局目标答案交给设备；搜索后发现查询返回 {discovery['result_count']} 条设备局部结果，并附真实 RGB 传感器图像。任务状态可经 A2A 查询，设备感知与执行经 MCP 调用，协调消息使用有限半径多跳通信。另完成第二轮在线演练，自然语言查询、进度刷新和 A2A 最终状态等 {len(online.get("checks", {}))} 项在线检查通过。

## 演示叙事

1. 用户查询人员与可用设备，四台设备应答，初始没有人员结果。
2. 两个空中/地面执行单元接受搜索分区，分层世界模型预演分工，真实模型从合法候选中选案。
3. 设备在局部范围与无遮挡视线内发现人员，搜索结果返回位置、节拍和 RGB 图像。
4. 地面设备沿道路路径行驶，完成核验/救援，任务状态持续回流。

## 逐任务结果

| 任务 | 动作 | 完成设备 | 完成节拍 | 状态 |
|---|---|---|---|---|
{task_lines}

## 交付文件

- `智联网小场景协同搜救.mp4`：真实场景帧与协议状态面板。
- `results/city_block/summary.json`、`validation.json`：汇总与独立检查。
- `results/city_block/task_evidence.csv`、`experiment_summary.csv`、`camera_evidence.csv`、`结果总表.csv`：可分析数据。
- `results/city_block/discovery_query.json`：局部搜索结果与证据路径。
- `docs/智联网小场景仿真硬件需求.md`、`docs/场景选型与智联网验证边界.md`：部署和边界。
- `closed_loop_v6/`、`iot_fabric/`：编排与搜索调度实现。

## 验证边界

- 世界模型为显式假设模型，未训练神经世界模型。
- 空中节点采用三维运动学模型，未验证旋翼动力学；地面车辆采用道路路径和真实车辆控制。
- 人员标签来自局部范围与无遮挡视线规则，未接入视觉识别模型；图像由真实传感器渲染。
- 本次为单街区、单种子机制验证，不宣称统计收益、大规模性能或真实机器人验证。
- 原生多旋翼、真实多机无线网络、视觉识别和跨厂商互操作留待后续。

## 复现

正式结果目录含场景配置、环境状态、Agent 状态、A2A/MCP 记录、逐任务证据和传感器帧。引擎大文件不放入结果包，按硬件文档在服务器端准备。展示界面不包含第三方方法名称；来源与许可见场景选型文档。
"""
    (run / "智联网小场景协同搜救验证报告.md").write_text(report)
    staging = ROOT / "results/iot_fabric/delivery_staging"
    if staging.exists():
        shutil.rmtree(staging)
    staging.mkdir(parents=True)
    shutil.copy2(video, staging / "智联网小场景协同搜救.mp4")
    preview = video.with_suffix(".png")
    if preview.exists():
        shutil.copy2(preview, staging / "智联网小场景协同搜救_关键帧.png")
    shutil.copytree(run, staging / "results/city_block")
    for directory in ["closed_loop_v6", "iot_fabric"]:
        shutil.copytree(ROOT / directory, staging / directory,
                        ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "static/.DS_Store"))
    for directory in ["closed_loop_v2", "closed_loop_v3", "closed_loop_v4", "closed_loop_v5"]:
        shutil.copytree(ROOT / directory, staging / directory, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    shutil.copy2(ROOT / "capture_iot_city.py", staging / "capture_iot_city.py")
    regression = ROOT / "results/iot_fabric/late_offer_regression.jsonl"
    if regression.exists():
        shutil.copy2(regression, staging / "results/protocol_regression.jsonl")
    (staging / "docs").mkdir()
    for name in ["智联网小场景仿真硬件需求.md", "场景选型与智联网验证边界.md"]:
        shutil.copy2(ROOT / "docs" / name, staging / "docs" / name)
    manifest = {"scope": "single_block_iot_search_rescue", "completed": True,
                "checks": validation["checks"], "online_checks": online["checks"], "files": {}}
    for path in sorted(staging.rglob("*")):
        if path.is_file():
            manifest["files"][str(path.relative_to(staging))] = {"bytes": path.stat().st_size, "sha256": sha256(path)}
    write_json(staging / "manifest.json", manifest)
    output = Path(output)
    with zipfile.ZipFile(output, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as archive:
        for path in sorted(staging.rglob("*")):
            if path.is_file():
                archive.write(path, path.relative_to(staging))
    with zipfile.ZipFile(output) as archive:
        if archive.testzip():
            raise RuntimeError("zip integrity check failed")
    digest = sha256(output)
    Path(str(output) + ".sha256").write_text(f"{digest}  {output.name}\n")
    print(json.dumps({"package": str(output), "bytes": output.stat().st_size, "sha256": digest,
                      "files": len(manifest["files"])}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir")
    parser.add_argument("video")
    parser.add_argument("output")
    args = parser.parse_args()
    main(args.run_dir, args.video, args.output)
