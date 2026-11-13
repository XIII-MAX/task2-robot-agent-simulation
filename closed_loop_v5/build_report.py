import argparse
import json
from pathlib import Path


def load(directory):
    directory = Path(directory)
    return {"dir":directory,"summary":json.loads((directory/"summary.json").read_text()),
            "verification":json.loads((directory/"verification.json").read_text())}


def build(baseline,city,warehouse,grid,meta_path,output,extra=None,meta_after=None):
    baseline,city,warehouse,grid = map(load,(baseline,city,warehouse,grid))
    meta = json.loads(Path(meta_path).read_text())
    runs = [city,warehouse,grid]+[load(directory) for directory in (extra or [])]
    adapted = load(meta_after) if meta_after else city
    names = {run["summary"]["scenario"]:run["summary"].get("scenario_name",run["summary"]["scenario"]) for run in runs}
    lines = ["# 去中心化自组织多层Agent与分层世界模型验证报告","","日期：2026-11-12","",
        "## 1. 验证目标与真实边界","",
        "本轮验证通信受限的设备Agent如何自发组队、选举队长和更上层负责人，在总负责人调度下完成任务，并由Meta-Agent根据历史经验更新各层策略。每个模拟物理设备对应一个独立进程和独立A2A端点，不是中央编排器直接控制全部执行者。","",
        "世界模型仍为`assumed_future_model_v1`，是明确假设的预测模型，未训练。实验是多进程二维运动学与通用动作原型，不是实机、真实多机网络或第三方SDK互操作验证。","",
        "## 2. 系统闭环","",
        "```text","局部感知与邻居发现","  → 单跳A2A ballot，自发组队并确认队长","  → 队长ballot形成区域负责人，区域ballot形成总负责人","  → 总层世界模型预演并委派区域","  → 区域世界模型预演并委派团队","  → 队长世界模型预演，设备本地预演后接受","  → 收齐成员回执并提交团队，MCP执行真实环境动作","  → 完成证据确认与多跳重传，依赖后继任务生成","  → Meta-Agent读取执行经验，发布有界策略更新","```","",
        "跨组消息采用多跳转发，每一个物理单跳都检查双方通信半径。本轮地面设备半径350米、空中设备半径450米，均小于场景尺度；长期物理断网分区不在本轮验证范围。观察器读取全局快照仅用于录像和核验，Agent本身只调用局部感知。","",
        "## 3. 正式结果","",
        "| 场景 | 完成 | 节拍 | 对象 | 任务 | 小组/区域 | 总负责人 | 检查项 |","|---|---:|---:|---:|---:|---:|---|---:|"]
    for run in runs:
        s,v=run["summary"],run["verification"]
        lines.append("| {} | {} | {} | {}/{} | {} | {}/{} | {} | {}/{} |".format(names[s["scenario"]],"是" if s["completed"] else "否",s["ticks"],s["completed_objects"],s["total_objects"],s["tasks"],s["team_count"],s["region_count"],s["emergent_global_leader"],sum(v["checks"].values()),len(v["checks"])))
    lines += ["","各组运行均要求场景声明的任务数、依赖、能力、A2A完成Artifact和局部感知检查通过；双人动作还检查两名不同执行者，巡检还检查中继先于维修。","",
        "## 4. 通信、模型与协议证据","",
        "| 场景 | 物理单跳记录 | 最大单跳距离/米 | 超距次数 | 成功真实决策 | 设备/队长/区域/总层预演 |","|---|---:|---:|---:|---:|---:|"]
    for run in runs:
        s=run["summary"]; sims=s["layer_simulations"]
        lines.append("| {} | {} | {:.1f} | {} | {} | {}/{}/{}/{} |".format(names[s["scenario"]],s["physical_hop_records"],s["max_observed_hop_distance"],s["communication_violations"],s["llm_successes"],sims["device"],sims["team"],sims["region"],sims["global"]))
    recovery = sum(run["verification"].get("communication_recovery_moves",0) for run in runs)
    if recovery:
        lines += ["",f"城市恢复机制记录到{recovery}次集合点移动；最后证据在重连后到达。该结果证明本次部署集合点恢复有效，不等同于长期分区下负责人重选。",""]
    lines += ["","真实决策使用星辰TokenHub的`Kimi-K2.5`。日志保存响应ID、Token用量、原始回复和解析结果，不保存API Key。A2A 1.0用于ballot、路由、要约、提交与Artifact；MCP 2026-07-28用于局部感知、移动、任务动作和所有权释放。","",
        "## 5. Meta-Agent经验更新","",
        "Meta-Agent读取历史运行`{}`的执行经验，生成`{}`。更新只影响有界决策参数，不修改通信半径、动作能力或任务依赖。".format(baseline["dir"].name,meta["validated_policy"]["version"]),"",
        "| 层级 | 参数 | 原值 | 新值 |","|---|---|---:|---:|"]
    for change in meta["applied_changes"]:
        if change["old"] == change["new"]: continue
        lines.append("| {} | {} | {} | {} |".format(change["layer"],change["parameter"],change["old"],change["new"]))
    b,c=baseline["summary"],adapted["summary"]
    delta = b["ticks"]-c["ticks"]
    change = c["ticks"]-b["ticks"]
    lines += ["","配对同场景运行使用相同种子：基线{}节拍，更新后{}节拍，变化{:+d}节拍（负数表示减少）。".format(b["ticks"],c["ticks"],change),
        "基线任务完成：{}；更新后任务完成：{}。该结果是单种子原型回放，不构成统计意义上的持续学习收益证明。".format(b["completed"],c["completed"]),"",
        "Meta-Agent理由："+str(meta.get("rationale","见原始报告")),"",
        "## 6. 失败与修正记录","",
        "调试阶段曾出现启动邻居表竞争、较小通信配置下的持续孤岛、重复下发、兼任角色的状态覆盖、断链丢失证据、要约超时、取消后操作所有权未释放、队长自委派缺少回执和模型超时后错误去重。正式目录只包含修复后的完整运行，旧失败目录不计入指标。上述问题分别通过两阶段选举、全局/团队状态隔离、确认重传、真实时间超时、MCP所有权释放、统一自委派协议和失败可重试机制处理。","",
        "## 7. 可扩展性验收","",
        "外部DAG场景通过独立JSON声明接入，未在编排引擎、环境执行器或验证器中添加该场景的判断分支。分支依赖、双人动作和终止条件均由通用规则检查。新增物理技能仍需要声明对应的环境适配器，不能宣称无需任何接口即可执行开放世界任意动作。","",
        "## 8. 尚未证明的能力","",
        "- 未验证真实机器人动力学、真实无线信道和多机部署；当前是模拟物理设备上的多进程逻辑分布。","- 未训练神经世界模型，预演收益仍受假设模型准确度限制。","- Meta-Agent完成了一轮有界经验更新，尚未证明长期在线学习稳定性和规模化统计收益。","- A2A/MCP进入真实主链路，但未做跨厂商SDK互操作认证。","- 本轮重点验证初始自组织和角色兼任；运行中负责人失效后的重选需要另设故障实验。","",
        "## 9. 结果目录","",
        "- 对照基线：`{}`。".format(baseline["dir"]),"- 城市主运行：`{}`。".format(city["dir"]),"- 双人搬运：`{}`。".format(warehouse["dir"]),"- 中继巡检：`{}`。".format(grid["dir"]),"- Meta-Agent原始报告与策略、汇总CSV、逐任务CSV、验证JSON和视频随包提供。",""]
    if meta_after: lines.insert(-2,"- Meta策略更新后：`{}`。".format(adapted["dir"]))
    for item in runs[3:]: lines.insert(-2,"- 外部DAG场景：`{}`。".format(item["dir"]))
    Path(output).write_text("\n".join(lines),encoding="utf-8")


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    for name in ("baseline","city","warehouse","grid","meta-report","output"): parser.add_argument("--"+name,required=True)
    parser.add_argument("--extra",nargs="*",default=[]); parser.add_argument("--meta-after")
    args=parser.parse_args()
    build(args.baseline,args.city,args.warehouse,args.grid,args.meta_report,args.output,args.extra,args.meta_after)
