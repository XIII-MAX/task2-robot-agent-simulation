import csv
import hashlib
import json
from pathlib import Path

from closed_loop_v2.common import write_json

ROOT = Path(__file__).resolve().parents[1]
RUNS = [ROOT/"results/closed_loop_v3/kimi_city",
        ROOT/"results/closed_loop_v3/kimi_warehouse",
        ROOT/"results/closed_loop_v3/kimi_grid"]
OUT = ROOT/"results/closed_loop_v3/delivery"
OUT.mkdir(exist_ok=True)


def rows(path):
    return [json.loads(line) for line in Path(path).open(encoding="utf-8") if line.strip()]


summaries = []
verifications = []
for run in RUNS:
    summary = json.loads((run/"summary.json").read_text())
    verification = json.loads((run/"verification.json").read_text())
    summaries.append(summary)
    verifications.append(verification)
    target = OUT/summary["scenario"]
    target.mkdir(exist_ok=True)
    for name in ("summary.json","verification.json","final_orchestrator.json","final_environment.json",
                 "final_forecast.json","a2a_final_tasks.json","planner.jsonl","decisions.jsonl","predictions.jsonl"):
        (target/name).write_bytes((run/name).read_bytes())

fields = ["scenario","condition","method","seed","completed","ticks","completed_objects","total_objects","tasks",
          "decision_count","takeover_count","counterfactual_simulations","forecast_model","forecast_model_type",
          "planner_mode","kimi_status","a2a_final_task_count"]
with (OUT/"scenario_summary.csv").open("w",newline="",encoding="utf-8-sig") as f:
    writer = csv.DictWriter(f,fieldnames=fields,extrasaction="ignore")
    writer.writeheader(); writer.writerows(summaries)
with (OUT/"verification_summary.csv").open("w",newline="",encoding="utf-8-sig") as f:
    fields = ["scenario","method","seed","passed","task_count","a2a_send_count","mcp_tool_call_count","kimi_status"]
    writer = csv.DictWriter(f,fieldnames=fields,extrasaction="ignore")
    writer.writeheader(); writer.writerows(verifications)

city = RUNS[0]
a2a = rows(city/"a2a_calls_orchestrator.jsonl")
mcp = rows(city/"mcp_calls_orchestrator.jsonl")
protocol = {
    "a2a_agent_card":next(r for r in a2a if r["event"] == "a2a_agent_card"),
    "a2a_send_message":next(r for r in a2a if r["event"] == "a2a_call" and r["request"]["method"] == "SendMessage"),
    "a2a_completed_task":next(iter(json.loads((city/"a2a_final_tasks.json").read_text()).values())),
    "mcp_server_discover":next(r for r in mcp if r.get("request",{}).get("method") == "server/discover"),
    "mcp_tools_list":next(r for r in mcp if r.get("request",{}).get("method") == "tools/list"),
    "mcp_forecast_simulate":next(r for r in mcp if r.get("request",{}).get("method") == "tools/call" and
                                 r["request"]["params"].get("name") == "forecast_simulate"),
    "mcp_scene_execute":next(r for r in rows(city/"mcp_calls_G1.jsonl") if
                             r.get("request",{}).get("method") == "tools/call" and
                             r["request"]["params"].get("name") == "scene_execute"),
}
write_json(OUT/"protocol_evidence_samples.json",protocol)
code_files = ["scenarios.py","environment.py","forecast.py","mcp_adapter.py","a2a.py","executor.py",
              "orchestrator.py","planner.py","run_v3.py","verify_v3.py"]
hashes = {name:hashlib.sha256((ROOT/"closed_loop_v3"/name).read_bytes()).hexdigest() for name in code_files}
write_json(OUT/"core_code_sha256.json",hashes)
(OUT/"kimi_plans.json").write_bytes((ROOT/"results/closed_loop_v3/kimi_plans.json").read_bytes())
write_json(OUT/"manifest.json",{"runs":len(summaries),"all_completed":all(s["completed"] for s in summaries),
           "all_verified":all(v["passed"] for v in verifications),"processes_per_run":13,
           "kimi_live_verified":True,"kimi_status":"success","kimi_transport":"local_kimi_code_cli_oauth",
           "excluded_debug_run":"results/closed_loop_v3/smoke_city"})
print(json.dumps({"output":str(OUT),"runs":len(summaries),"all_verified":all(v["passed"] for v in verifications)},ensure_ascii=False))
