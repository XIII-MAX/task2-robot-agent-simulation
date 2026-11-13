import argparse
import json
from pathlib import Path
from closed_loop_v2.common import write_json
from closed_loop_v5.scenarios import load_scenario


def rows(path):
    path = Path(path)
    return [json.loads(line) for line in path.open(encoding="utf-8") if line.strip()] if path.exists() else []


def verify(run_dir):
    run_dir = Path(run_dir)
    summary = json.loads((run_dir/"summary.json").read_text())
    scenario = load_scenario(summary["scenario"])
    env = json.loads((run_dir/"final_environment.json").read_text())
    agents = json.loads((run_dir/"final_agents.json").read_text())
    global_state = json.loads((run_dir/"final_global.json").read_text())
    artifacts = json.loads((run_dir/"a2a_final_tasks.json").read_text())
    records = global_state["task_records"]
    expected_tasks = len(scenario["initial_tasks"])+scenario["object_count"]*len(scenario["object_workflow"])
    agent_logs = {agent_id:rows(run_dir/f"{agent_id}.jsonl") for agent_id in agents}
    model_logs = {agent_id:rows(run_dir/f"{agent_id}_world_models.jsonl") for agent_id in agents}
    transport = [row for agent_id in agents for row in rows(run_dir/f"{agent_id}_transport.jsonl")]
    hops = [row for row in transport if row["event"] == "a2a_physical_hop"]
    all_logs = [row for log in agent_logs.values() for row in log]
    all_models = [row for log in model_logs.values() for row in log]
    checks = {}
    checks["complete_with_declared_dag_counts"] = (summary["completed"] and len(records) == expected_tasks and
        len(env["objects"]) == scenario["object_count"] and all(t["status"] == "completed" for t in records) and
        all(o["completed"] for o in env["objects"]))
    checks["arbitrary_dag_dependencies_respected"] = all(t["completed_tick"] >= next(d["completed_tick"] for d in records if d["id"] == dep)
        for t in records for dep in t.get("depends_on",[]))
    checks["capabilities_respected"] = all(t["action"] in agents[t["completion_agent"]]["agent"]["capabilities"]
        for t in records)
    checks["physical_neighbor_communication_only"] = bool(hops) and all(h.get("distance",0) <= h.get("radius",0)+1e-6 for h in hops)
    checks["actual_multihop_forwarding"] = any(h.get("hop_count",1) > 1 for h in hops)
    checks["emergent_three_tier_leadership"] = (summary["team_count"] >= 2 and summary["region_count"] >= 1 and
        any(r["event"] == "emergent_team_leader" for r in all_logs) and
        any(r["event"] == "emergent_region_leader" for r in all_logs) and
        any(r["event"] == "emergent_global_leader" for r in all_logs))
    checks["hierarchical_task_path"] = all(any(r["event"] == "layer_plan_selected" and r["layer"] == layer for r in all_logs)
        for layer in ("global","region","team")) and any(r["event"] == "local_task_accepted" for r in all_logs)
    checks["world_model_at_every_layer"] = all(any(r["event"] == "layer_counterfactual_simulation" and r["layer"] == layer
        for r in all_models) for layer in ("device","team","region","global"))
    checks["models_local_and_explicitly_assumed"] = all(s["model_scopes"][layer]["model_type"] == "explicit_assumption_not_trained"
        for s in agents.values() for layer in ("device","team","region","global"))
    checks["real_xingchen_decisions"] = (summary["llm_successes"] >= 4 and
        global_state["mission"]["planner_mode"] == "xingchen_live" and any(r["event"] == "llm_decision" and
        r.get("status") == "success" and r.get("response_id") for r in all_logs))
    checks["agents_use_local_sense_not_global_snapshot"] = all(not any(
        r.get("request",{}).get("params",{}).get("arguments",{}).get("agent_id") != agent_id
        for r in rows(run_dir/f"mcp_calls_{agent_id}.jsonl")
        if r.get("request",{}).get("params",{}).get("name") == "scene_sense") for agent_id in agents)
    checks["a2a_completion_artifacts"] = len(artifacts) >= expected_tasks and all(
        r["status"]["state"] == "TASK_STATE_COMPLETED" and r.get("artifacts") for r in artifacts.values())
    environment_completions = [r for r in rows(run_dir/"environment.jsonl") if r["event"] == "environment_task_completed"]
    task_map = {task["id"]:task for task in records}
    checks["declared_team_composition_matches_environment"] = all(
        r["task_id"] in task_map and r["team_size"] == task_map[r["task_id"]].get("team_size",1) and
        len(set(r["participants"])) == r["team_size"] for r in environment_completions)
    checks["declared_terminal_conditions_met"] = all(all(action in obj["completed_actions"] for action in scenario["object_terminal_actions"])
        for obj in env["objects"])
    checks["multiple_teams_execute"] = len({r["owner"] for r in all_models if r["event"] == "layer_counterfactual_simulation" and r["layer"] == "team"}) >= 2
    checks["no_unhandled_agent_loop_error"] = not any(r["event"] == "loop_error" for r in all_logs)
    result = {"scenario":summary["scenario"],"seed":summary["seed"],"passed":all(checks.values()),"checks":checks,
              "tasks":len(records),"expected_tasks":expected_tasks,"objects":len(env["objects"]),
              "physical_hops":len(hops),"communication_recovery_moves":sum(r["event"]=="communication_recovery_move" for r in all_logs),"llm_calls":summary["llm_calls"],"llm_successes":summary["llm_successes"],
              "llm_retry_or_error_calls":summary["llm_calls"]-summary["llm_successes"]}
    write_json(run_dir/"verification.json",result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(); parser.add_argument("run_dir"); args = parser.parse_args()
    result = verify(args.run_dir)
    print(json.dumps(result,ensure_ascii=False,indent=2))
    raise SystemExit(0 if result["passed"] else 1)
