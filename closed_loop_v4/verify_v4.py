import argparse
import json
from pathlib import Path

from closed_loop_v2.common import write_json


def rows(path):
    path=Path(path)
    if not path.exists(): return []
    return [json.loads(x) for x in path.open(encoding="utf-8") if x.strip()]


def verify(run_dir):
    run_dir=Path(run_dir)
    summary=json.loads((run_dir/"summary.json").read_text())
    final=json.loads((run_dir/"final_orchestrator.json").read_text())
    env=json.loads((run_dir/"final_environment.json").read_text())
    forecast=json.loads((run_dir/"final_forecast.json").read_text())
    a2a_final=json.loads((run_dir/"a2a_final_tasks.json").read_text())
    orch=rows(run_dir/"orchestrator.jsonl")
    a2a=rows(run_dir/"a2a_calls_orchestrator.jsonl")
    env_events=rows(run_dir/"environment.jsonl")
    expected={"city_rescue":(20,6),"warehouse_coop":(15,3),"grid_relay":(12,4)}
    tasks,objects=expected[summary["scenario"]]
    checks={}
    checks["complete_with_scenario_specific_counts"]=(summary["completed"] and len(final["tasks"])==tasks and
        len(env["objects"])==objects and all(t["status"]=="completed" for t in final["tasks"]) and
        all(o["completed"] for o in env["objects"]))
    checks["dependencies_respected"] = all(t["completed_tick"] >= next(d["completed_tick"] for d in final["tasks"] if d["id"]==dep)
        for t in final["tasks"] for dep in t.get("depends_on",[]))
    checks["capabilities_respected"] = all(t["action"] in next(a["capabilities"] for a in final["agents"] if a["id"]==t["completion_agent"])
        for t in final["tasks"])
    checks["a2a_cards_and_completed_artifacts"]=(len([r for r in a2a if r["event"]=="a2a_agent_card"])==8 and
        len(a2a_final)==tasks and all(r["task"]["status"]["state"]=="TASK_STATE_COMPLETED" and r["task"]["artifacts"]
        for r in a2a_final.values()))
    mcp=rows(run_dir/"mcp_calls_orchestrator.jsonl")
    checks["mcp_main_loop_and_meta"]=(any(r.get("request",{}).get("method")=="server/discover" for r in mcp) and
        any(r.get("request",{}).get("method")=="tools/list" for r in mcp) and all(
        r["request"]["params"]["_meta"]["io.modelcontextprotocol"]["protocolVersion"]=="2026-07-28"
        for r in mcp if "request" in r))
    observations=rows(run_dir/"forecast.jsonl")
    checks["objects_have_prior_local_observation"] = all(any(r["agent_id"]==e["source_agent"] and
        e["object_id"] in r["objects"] and (r["tick"]<=e["tick"] or r["wall_time"]<=e["wall_time"])
        for r in observations) for e in orch if e["event"]=="object_reported_and_task_created")
    checks["real_kimi_plan_used"]=(summary["planner_mode"]=="kimi_live" and summary["kimi_status"]=="success")
    checks["forecast_explicitly_not_trained"] = forecast["model_type"]=="explicit_assumption_not_trained"
    if summary["scenario"]=="warehouse_coop":
        team_events=[r for r in env_events if r.get("action") in ("lift","transport")]
        checks["lift_and_transport_have_two_distinct_agents"]=(len({r["task_id"] for r in team_events})==6 and all(
            r["team_size"]==2 and len(set(r["participants"]))==2 for r in team_events))
        checks["cargo_reaches_delivery_zone"] = all(o["completed"] and o["x"]==545 and o["y"]==340 for o in env["objects"])
    if summary["scenario"]=="grid_relay":
        relay=next(r for r in env_events if r["event"]=="environment_task_completed" and r["task_id"]=="RELAY")
        repairs=[r for r in env_events if r.get("action")=="repair"]
        checks["relay_precedes_all_repairs"] = len(repairs)==4 and all(r["tick"]>=relay["tick"] for r in repairs)
    agent_logs=[]
    for name in [f"G{i}" for i in range(1,5)]+[f"U{i}" for i in range(1,5)]:
        agent_logs.extend(rows(run_dir/f"{name}.jsonl"))
    checks["no_unhandled_agent_loop_error"] = not any(r["event"]=="loop_error" for r in agent_logs)
    result={"scenario":summary["scenario"],"seed":summary["seed"],"passed":all(checks.values()),"checks":checks,
            "tasks":tasks,"objects":objects,"a2a_final_tasks":len(a2a_final)}
    write_json(run_dir/"verification.json",result)
    return result


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("run_dir")
    args=parser.parse_args()
    result=verify(args.run_dir)
    print(json.dumps(result,ensure_ascii=False,indent=2))
    raise SystemExit(0 if result["passed"] else 1)
