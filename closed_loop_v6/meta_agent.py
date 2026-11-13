import argparse
import json
from collections import defaultdict
from pathlib import Path

from closed_loop_v2.common import JsonlLog, write_json
from closed_loop_v5.llm import XingchenAgentModel
from closed_loop_v5.policy import DEFAULT_POLICY, validate_update


def rows(path):
    return [json.loads(line) for line in Path(path).open(encoding="utf-8") if line.strip()] if Path(path).exists() else []


def learn(history_dirs,output,report_path,previous_policy=None):
    experiences = []
    for directory in history_dirs:
        directory = Path(directory)
        summary = json.loads((directory/"summary.json").read_text())
        agents = json.loads((directory/"final_agents.json").read_text())
        calibration = defaultdict(list)
        selected = defaultdict(int)
        errors = 0
        for agent_id in agents:
            for row in rows(directory/f"{agent_id}_world_models.jsonl"):
                if row["event"] == "layer_model_calibrated":
                    calibration[row["layer"]].append(row["measured_speed"]/row["previous_speed"])
                if row["event"] == "layer_counterfactual_simulation":
                    selected[row["layer"]] += row["candidate_count"]
            errors += sum(row["event"] == "loop_error" for row in rows(directory/f"{agent_id}.jsonl"))
        experiences.append({"run":directory.name,"scenario":summary["scenario"],"ticks":summary["ticks"],
            "completed":summary["completed"],"tasks":summary["tasks"],"team_count":summary["team_count"],
            "region_count":summary["region_count"],"layer_simulations":summary["layer_simulations"],
            "candidate_counts_by_layer":dict(selected),"speed_feedback_ratio_by_layer":{
                layer:round(sum(values)/len(values),4) for layer,values in calibration.items()},
            "loop_errors":errors})
    log = JsonlLog(Path(output).parent/"meta_agent.jsonl")
    llm = XingchenAgentModel("META",log)
    current = previous_policy or DEFAULT_POLICY
    result = llm.decide("meta","你是Meta-Agent。根据系统真实执行经验改进设备、队长、区域、总层Agent的有界策略参数。不得修改物理约束、动作能力或任务依赖。输出version以及device/team/region/global四个字典；可调整risk_weight、makespan_weight、total_weight、acceptance_threshold、leader_degree_weight。至少根据经验改变一个参数，并输出中文rationale。",
        {"experiences":experiences,"current_policy":current,
         "bounds":{"risk_weight":[.02,.5],"makespan_weight":[.5,2],"total_weight":[.02,.5],
                   "acceptance_threshold":[.45,.8],"leader_degree_weight":[0,6]}})
    updated,changes = validate_update(current,result)
    write_json(output,updated)
    report = {"meta_agent":"Xingchen Kimi-K2.5 live","model":llm.model,"llm_calls":llm.calls,"llm_successes":llm.successes,
              "history":history_dirs,"experiences":experiences,"proposed":result,"validated_policy":updated,
              "applied_changes":changes,"rationale":result.get("rationale"),
              "safety":"仅更新有界决策参数，不修改物理通信、能力和依赖约束"}
    write_json(report_path,report)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--history",nargs="+",required=True); parser.add_argument("--output",required=True)
    parser.add_argument("--report",required=True); parser.add_argument("--previous-policy")
    args = parser.parse_args()
    previous = json.loads(Path(args.previous_policy).read_text()) if args.previous_policy else None
    report = learn(args.history,args.output,args.report,previous)
    print(json.dumps(report,ensure_ascii=False,indent=2))
