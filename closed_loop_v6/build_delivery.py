import argparse
import csv
import json
from pathlib import Path
from closed_loop_v2.common import write_json


def rows(path):
    path = Path(path)
    return [json.loads(line) for line in path.open(encoding="utf-8") if line.strip()] if path.exists() else []


def scenario_payload(run_dir):
    run_dir = Path(run_dir)
    summary = json.loads((run_dir/"summary.json").read_text())
    verification = json.loads((run_dir/"verification.json").read_text())
    global_state = json.loads((run_dir/"final_global.json").read_text())
    final_environment = json.loads((run_dir/"final_environment.json").read_text())
    agents = json.loads((run_dir/"final_agents.json").read_text())
    events,models = [],[]
    for agent_id in agents:
        events += rows(run_dir/f"{agent_id}.jsonl")
        models += rows(run_dir/f"{agent_id}_world_models.jsonl")
    events.sort(key=lambda r:r.get("wall_time",0)); models.sort(key=lambda r:r.get("wall_time",0))
    snapshots = rows(run_dir/"snapshots.jsonl")
    if not snapshots or snapshots[-1]["environment"]["tick"] < final_environment["tick"]:
        snapshots.append({"environment":final_environment,"agents":agents})
    return {"run":run_dir.name,"id":summary["scenario"],"name":summary.get("scenario_name",summary["scenario"]),
        "summary":summary,"verification":verification,"mission":global_state["mission"],"final_global":global_state,"snapshots":snapshots,
        "events":events,"model_events":models,"final_agents":agents}


def build(run_dirs,meta_report,output_js,summary_csv,task_csv,extra_runs=None):
    scenarios = [scenario_payload(d) for d in run_dirs]
    csv_scenarios = scenarios+[scenario_payload(d) for d in (extra_runs or [])]
    meta = json.loads(Path(meta_report).read_text()) if meta_report and Path(meta_report).exists() else None
    Path(output_js).write_text("window.DISTRIBUTED_V5_DATA="+json.dumps({"scenarios":scenarios,"meta":meta},ensure_ascii=False,separators=(",",":"))+";",encoding="utf-8")
    with Path(summary_csv).open("w",encoding="utf-8-sig",newline="") as f:
        fields = ["run","scenario","seed","completed","ticks","tasks","completed_objects","total_objects","team_count","region_count","emergent_global_leader","llm_calls","llm_successes","physical_hop_records","communication_violations","device_simulations","team_simulations","region_simulations","global_simulations"]
        writer = csv.DictWriter(f,fieldnames=fields); writer.writeheader()
        for item in csv_scenarios:
            s = item["summary"]
            writer.writerow({"run":item["run"],**{k:s.get(k) for k in fields if k != "run"},**{f"{layer}_simulations":s["layer_simulations"][layer] for layer in ("device","team","region","global")}})
    with Path(task_csv).open("w",encoding="utf-8-sig",newline="") as f:
        fields = ["run","scenario","task_id","action","object_id","status","created_tick","completed_tick","completion_agent","depends_on","team_size"]
        writer = csv.DictWriter(f,fieldnames=fields); writer.writeheader()
        for item in csv_scenarios:
            for task in item["final_global"]["task_records"]:
                writer.writerow({"run":item["run"],"scenario":item["id"],"task_id":task["id"],"action":task["action"],"object_id":task.get("object_id"),
                    "status":task["status"],"created_tick":task.get("created_tick"),"completed_tick":task.get("completed_tick"),
                    "completion_agent":task.get("completion_agent"),"depends_on":"|".join(task.get("depends_on",[])),"team_size":task.get("team_size",1)})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(); parser.add_argument("--runs",nargs="+",required=True)
    parser.add_argument("--meta-report"); parser.add_argument("--extra-runs",nargs="*",default=[]); parser.add_argument("--output-js",required=True)
    parser.add_argument("--summary-csv",required=True); parser.add_argument("--task-csv",required=True)
    args = parser.parse_args(); build(args.runs,args.meta_report,args.output_js,args.summary_csv,args.task_csv,args.extra_runs)
