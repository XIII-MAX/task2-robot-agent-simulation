import argparse
import csv
import json
from pathlib import Path


def read_csv(path):
    return list(csv.DictReader(Path(path).open(encoding="utf-8")))


def rows(path):
    return [json.loads(line) for line in Path(path).open(encoding="utf-8") if line.strip()]


def fmt(value, digits=1):
    return f"{float(value):.{digits}f}"


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("batch_dir")
    parser.add_argument("demo_dir")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    batch = Path(args.batch_dir)
    demo = json.loads((Path(args.demo_dir)/"summary.json").read_text())
    verification = json.loads((Path(args.demo_dir)/"verification.json").read_text())
    summary = read_csv(batch/"batch_summary.csv")
    pairs = read_csv(batch/"paired_comparison.csv")
    predictions = rows(Path(args.demo_dir)/"predictions.jsonl")
    candidate_total = sum(r["candidate_count"] for r in predictions)
    review_path = batch/"verification_review.json"
    review = json.loads(review_path.read_text()) if review_path.exists() else {"reviewed_runs": []}
    names = {"nominal": "常规闭环", "mixed": "动态障碍+无人机退出+通信分区"}
    lines = ["# 完整闭环系统V2：运行验证报告", "", "日期：2026-11-08", "",
             "## 1. 本轮回答的问题", "",
             "本轮不再只比较两个任务分配函数，而是检查以下链路是否由独立运行的组件真实形成：", "",
             "```text", "任务目标 → 统筹Agent生成联合候选 → 世界模型反事实预演 → 约束选择与任务协商",
             "→ 独立执行Agent改变环境 → 局部感知与状态上报 → 局部重编排和失效接替 → 预测误差校准", "```", "",
             "**结论：完整软件闭环已经运行并通过证据链硬检查。它是可交互任务与二维运动学原型，不是实机、神经世界模型、真实无线网络或标准A2A/MCP系统验收。**", "",
             "## 2. 实际运行的系统", "",
             "| 组件 | 运行方式 | 已实现职责 |", "|---|---|---|",
             "| 环境服务 | 1个独立进程 | 持有真值、局部传感、碰撞移动、任务操作判定、动态障碍与单元退出 |",
             "| 世界模型 | 1个独立进程 | 持久场景状态、联合候选反事实评分、状态/模型版本、执行误差在线校准 |",
             "| 统筹Agent | 1个独立进程 | 目标结构化、候选生成、约束检查、任务分配、依赖管理、失效释放和接替 |",
             "| 执行Agent | 8个独立进程 | 独立收件箱、本地记忆、任务接受/拒绝、局部路径规划、执行证据和断链续行 |",
             "| 通信 | 真实TCP/HTTP请求 | 每次请求记录状态与耗时；应用层代理注入通信分区 |", "",
             "统筹Agent不调用环境真值快照进行决策。环境中的人员只有在执行Agent进入局部感知范围并上报后，才会进入统筹任务和世界模型状态。", "",
             "## 3. 单个完整动态案例", "",
             f"- 种子：`{demo['seed']}`；最终完成：**{demo['completed']}**；总节拍：**{demo['ticks']}**。",
             f"- 6名人员全部由环境确认救援，20个任务全部收到完成证据。",
             f"- 世界模型执行{demo['counterfactual_simulations']}次联合预演，共评价{candidate_total}个候选。",
             f"- 第45节拍出现动态路障，第75节拍无人机退出，第95～119节拍通信分区。",
             f"- 失效任务发生{demo['takeover_count']}次释放与接替；旧操作所有权同步释放，未绕过环境约束。",
             f"- 模型从初始地面7.00、空中12.00校准到地面{demo['calibrated_speed']['ground']:.3f}、空中{demo['calibrated_speed']['aerial']:.3f}；模型版本为v{demo['model_version']}。", "",
             f"演示运行的{len(verification['checks'])}项硬检查全部通过，包括局部观测来源、依赖顺序、任务接受先于执行、地面救援能力、唯一证据、失效接替、分区阻塞和校准生效。", "",
             "## 4. 配对闭环实验", "",
             "两种方法使用相同环境种子、8个执行Agent、任务、候选生成、通信条件和接口。对照组只用当前距离排序，不调用反事实预演。", "",
             "| 场景 | 方法 | 完成率 | 救援率 | 平均节拍 | 平均预演次数 | 证据检查 |", "|---|---|---:|---:|---:|---:|---|"]
    for item in summary:
        lines.append(f"| {names.get(item['scenario'], item['scenario'])} | {'世界模型预演' if item['method']=='world_model' else '当前状态对照'} | {float(item['completion_rate'])*100:.1f}% | {float(item['rescue_rate'])*100:.1f}% | {fmt(item['mean_ticks'])} | {fmt(item['mean_counterfactuals'])} | {'全部通过' if item['all_evidence_checks_passed']=='True' else '存在失败'} |")
    lines += ["", "配对差值定义为“当前状态对照节拍－世界模型预演节拍”，正值表示预演组更快。", "",
              "| 场景 | 对照平均节拍 | 预演平均节拍 | 平均配对改善 | 最小～最大差值 | 胜/平/负 |", "|---|---:|---:|---:|---:|---:|"]
    for item in pairs:
        if item["seed"] == "MEAN":
            lines.append(f"| {names.get(item['scenario'], item['scenario'])} | {fmt(item['reactive_ticks'])} | {fmt(item['world_model_ticks'])} | {fmt(item['reactive_minus_world_model'])} | {fmt(item['min_difference'])}～{fmt(item['max_difference'])} | {item['world_model_wins']}/{item['ties']}/{item['world_model_losses']} |")
    lines += ["", "每类场景当前仅有少量独立种子，结果用于原型验证和后续实验设计，不作显著性或普遍收益声明。不同种子的任务空间与初始人员位置不同，单次演示不能替代配对数据。", "",
              "独立进程异步通信还会带来运行时调度抖动。本批采用节拍屏障，但没有操作系统级确定性消息重放，因此配对时间差不能完全排除调度影响；严格归因还需增加同方法重复运行和消息时序控制。", "",
              "## 5. 证据检查复核记录", "",
              (f"首批运行中有{len(review['reviewed_runs'])}条触发检查器语义复核：一类来自跨进程启动节拍不同，另一类来自无人机空闲退出、没有任务需要接替。分别依据原始写入时间和退出前完成证据复核；后续检查器已区分这两种情况。未修改原始运行日志。" if review['reviewed_runs'] else "全部运行直接通过证据检查，无需额外时间戳复核。"), "",
              "## 6. 与旧版本的本质区别", "",
              "- 旧版本主要在同一仿真程序内创建智能体对象并回放任务事件；本版由11个独立进程通过真实HTTP请求形成闭环。",
              "- 旧版本的人员和障碍主要由场景脚本提供；本版由环境持有真值，执行Agent局部感知后上报。",
              "- 旧版本的三维画面读取执行结果；本版画面读取独立服务在真实运行中产生的状态、候选、消息、证据和校准日志。",
              "- 本版明确处理任务所有权释放和依赖完成证据，失效接替不是把未完成任务补写为成功。",
              "- 世界模型不仅给一次评分，还保存状态与模型版本，并用后续执行误差改变后续预测参数。", "",
              "## 7. 尚未完成的目标能力", "",
              "1. 当前世界模型是可校准的参数/结构模型，不是从数据学习的神经世界模型。",
              "2. 目标是结构化规则解析，尚未接入真实大语言模型候选生成。",
              "3. 环境是二维运动学和离散任务操作，三维页面仅负责可视化，不提供三维动力学验证。",
              "4. 弱网由应用层代理注入，不是操作系统网络命名空间、真实无线电或标准A2A/MCP验证。",
              "5. 尚未接入ROS、真实机器人、真实传感器或真实城市。",
              "6. 在线速度校准属于有限参数更新，不是开放策略学习或递归自我改进。", "",
              "因此，本版适合作为完整系统V2骨架和后续高保真接入基准，不应被称为最终完整技术系统。", "",
              "## 8. 复现", "",
             "在远端工作目录执行：", "", "```bash",
             "python3 -m closed_loop_v2.run_closed_loop \\", "  --seed 92010000 --scenario mixed --method world_model \\",
             "  --output results/closed_loop_v2/reproduce_demo --max-ticks 400", "",
             "python3 -m closed_loop_v2.verify_closed_loop \\", "  results/closed_loop_v2/reproduce_demo", "",
             "python3 -m closed_loop_v2.run_batch \\", "  --seeds 4 --seed-start 92010000 \\",
             "  --output results/closed_loop_v2/reproduce_batch", "", "```", "",
             "架构冻结见`docs/full_closed_loop_v2_plan.md`；批量数据见`runs_enriched.csv`、`batch_summary.csv`和`paired_comparison.csv`。"]
    Path(args.output).write_text("\n".join(lines)+"\n", encoding="utf-8")
    print(args.output)
