import argparse
import json
from pathlib import Path

from closed_loop_v2.common import write_json


def rows(path):
    path = Path(path)
    if not path.exists():
        return []
    return [json.loads(line) for line in path.open(encoding="utf-8") if line.strip()]


def verify(run_dir):
    run_dir = Path(run_dir)
    summary = json.loads((run_dir/"summary.json").read_text())
    final = json.loads((run_dir/"final_orchestrator.json").read_text())
    env = json.loads((run_dir/"final_environment.json").read_text())
    forecast = json.loads((run_dir/"final_forecast.json").read_text())
    a2a_final = json.loads((run_dir/"a2a_final_tasks.json").read_text())
    orch = rows(run_dir/"orchestrator.jsonl")
    a2a_calls = rows(run_dir/"a2a_calls_orchestrator.jsonl")
    mcp_orch = rows(run_dir/"mcp_calls_orchestrator.jsonl")
    evidence = [r for r in orch if r["event"] == "completion_evidence_accepted"]
    checks = {}
    checks["scenario_task_chain_completed"] = summary["completed"] and len(final["tasks"]) == 20 and all(
        t["status"] == "completed" for t in final["tasks"])
    checks["all_six_objects_completed_by_environment"] = len(env["objects"]) == 6 and all(
        o["completed"] for o in env["objects"])
    checks["twenty_unique_completion_evidence"] = len(evidence) == 20 and len({e["evidence_id"] for e in evidence}) == 20
    checks["dependencies_completed_before_dependent_creation"] = all(
        t["created_tick"] >= next(d["completed_tick"] for d in final["tasks"] if d["id"] == dep)
        for t in final["tasks"] for dep in t.get("depends_on",[]))
    checks["all_actions_within_declared_capabilities"] = all(
        t["action"] in next(a["capabilities"] for a in final["agents"] if a["id"] == t["completion_agent"])
        for t in final["tasks"])
    checks["a2a_agent_cards_discovered"] = len([r for r in a2a_calls if r["event"] == "a2a_agent_card"]) == 8
    sends = [r for r in a2a_calls if r["event"] == "a2a_call" and r["request"]["method"] == "SendMessage"]
    checks["a2a_send_message_used_for_dispatch"] = len(sends) >= 20 and all(
        r["request"]["params"]["message"]["role"] == "ROLE_USER" and
        "kind" not in r["request"]["params"]["message"]["parts"][0] for r in sends)
    checks["a2a_final_tasks_have_completed_artifacts"] = len(a2a_final) == 20 and all(
        record["task"]["status"]["state"] == "TASK_STATE_COMPLETED" and
        record["task"]["artifacts"][0]["parts"][0]["data"]["evidence_id"] for record in a2a_final.values())
    checks["mcp_discover_and_tools_list_in_main_loop"] = any(
        r.get("request",{}).get("method") == "server/discover" for r in mcp_orch) and any(
        r.get("request",{}).get("method") == "tools/list" for r in mcp_orch)
    mcp_calls = []
    for path in run_dir.glob("mcp_calls_*.jsonl"):
        mcp_calls.extend(rows(path))
    valid_meta = [r for r in mcp_calls if "request" in r]
    checks["mcp_requests_carry_required_meta"] = bool(valid_meta) and all(
        r["request"]["params"]["_meta"]["io.modelcontextprotocol"]["protocolVersion"] == "2026-07-28" and
        "clientInfo" in r["request"]["params"]["_meta"]["io.modelcontextprotocol"] and
        "clientCapabilities" in r["request"]["params"]["_meta"]["io.modelcontextprotocol"] for r in valid_meta)
    server_calls = rows(run_dir/"mcp_server.jsonl")
    checks["mcp_environment_actions_and_forecast_called"] = sum(
        r.get("method") == "tools/call" for r in server_calls) >= 20 and any(
        r.get("request",{}).get("method") == "tools/call" and
        r["request"]["params"].get("name") == "forecast_simulate" for r in mcp_orch)
    checks["forecast_is_explicit_assumption_not_trained"] = forecast["model_type"] == "explicit_assumption_not_trained"
    observations = rows(run_dir/"forecast.jsonl")
    checks["reported_object_has_prior_local_observation"] = all(
        any(r["agent_id"] == event["source_agent"] and event["object_id"] in r["objects"] and
            (r["tick"] <= event["tick"] or r["wall_time"] <= event["wall_time"]) for r in observations)
        for event in orch if event["event"] == "object_reported_and_task_created")
    checks["kimi_status_is_not_fabricated"] = (
        (summary["kimi_status"] == "credential_missing" and summary["planner_mode"] == "deterministic_fallback") or
        (summary["kimi_status"] == "success" and summary["planner_mode"] == "kimi_live") or
        summary["kimi_status"] == "api_error")
    releases = [r for r in orch if r["event"] == "task_released_for_takeover"]
    ownership_releases = [r for r in rows(run_dir/"environment.jsonl") if r["event"] == "operation_ownership_released"]
    checks["failed_agent_tasks_safely_released_or_already_complete"] = (
        bool(releases) and all(any(o["task_id"] == r["task_id"] for o in ownership_releases) for r in releases)) or not releases
    checks["failed_agent_did_not_complete_after_failure"] = not any(
        e["agent_id"] == "U1" and e["completed_tick"] >= 75 for e in evidence)
    agent_logs = []
    for name in [f"G{i}" for i in range(1,5)]+[f"U{i}" for i in range(1,5)]:
        agent_logs.extend(rows(run_dir/f"{name}.jsonl"))
    checks["no_unhandled_agent_loop_error"] = not any(r["event"] == "loop_error" for r in agent_logs)
    result = {"scenario":summary["scenario"],"method":summary["method"],"seed":summary["seed"],
              "passed":all(checks.values()),"checks":checks,"task_count":len(final["tasks"]),
              "a2a_send_count":len(sends),"mcp_tool_call_count":sum(r.get("method") == "tools/call" for r in server_calls),
              "kimi_status":summary["kimi_status"]}
    write_json(run_dir/"verification.json",result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir")
    args = parser.parse_args()
    result = verify(args.run_dir)
    print(json.dumps(result,ensure_ascii=False,indent=2))
    raise SystemExit(0 if result["passed"] else 1)
