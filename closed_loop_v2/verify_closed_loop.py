import argparse
import json
from pathlib import Path

from closed_loop_v2.common import write_json


def rows(path):
    path = Path(path)
    if not path.exists():
        return []
    return [json.loads(line) for line in path.open(encoding="utf-8") if line.strip()]


def verify_run(run_dir):
    run_dir = Path(run_dir)
    summary = json.loads((run_dir/"summary.json").read_text())
    final = json.loads((run_dir/"final_orchestrator.json").read_text())
    env = json.loads((run_dir/"final_environment.json").read_text())
    wm = json.loads((run_dir/"final_world_model.json").read_text())
    orch = rows(run_dir/"orchestrator.jsonl")
    predictions = rows(run_dir/"predictions.jsonl")
    calibrations = rows(run_dir/"calibration.jsonl")
    agent_logs = {name: rows(run_dir/f"{name}.jsonl") for name in
                  [f"G{i}" for i in range(1, 5)]+[f"U{i}" for i in range(1, 5)]}
    accepted = {r["task_id"]: r for logs in agent_logs.values() for r in logs
                if r["event"] == "task_accepted"}
    evidence = [r for r in orch if r["event"] == "completion_evidence_accepted"]
    checks = {}
    checks["all_twenty_tasks_completed"] = len(final["tasks"]) == 20 and all(
        t["status"] == "completed" for t in final["tasks"])
    checks["all_six_rescued_by_environment"] = len(env["persons"]) == 6 and all(
        p["rescued"] for p in env["persons"])
    checks["acceptance_precedes_environment_evidence"] = all(
        e["task_id"] in accepted and accepted[e["task_id"]]["tick"] <= e["completed_tick"]
        for e in evidence)
    checks["twenty_unique_completion_evidence"] = len(evidence) == 20 and len(
        {e["evidence_id"] for e in evidence}) == 20
    checks["verification_precedes_rescue_creation"] = all(
        final_task["created_tick"] >= next(t["completed_tick"] for t in final["tasks"]
                                           if t["id"] == final_task["depends_on"])
        for final_task in final["tasks"] if final_task["kind"] == "rescue")
    checks["rescue_only_assigned_to_ground"] = all(
        t["completion_agent"].startswith("G") for t in final["tasks"] if t["kind"] == "rescue")
    checks["unique_final_task_owners"] = len([
        (t["id"], t["assigned_agent"]) for t in final["tasks"]]) == 20
    observations = [r for r in rows(run_dir/"world_model.jsonl") if r["event"] == "observation"]
    checks["reported_person_has_prior_local_observation"] = all(
        any(r["agent_id"] == event["source_agent"] and
            (r["tick"] <= event["tick"] or r["wall_time"] <= event["wall_time"]) and
            event["person_id"] in r["observed_persons"] for r in observations)
        for event in orch if event["event"] == "person_reported_and_task_created")
    checks["model_calibration_changed_parameters"] = bool(calibrations) and any(
        abs(r["calibrated_speed"]-r["previous_speed"]) > 0 for r in calibrations)
    versions = [r["model_version"] for r in calibrations]
    checks["model_version_monotonic"] = versions == sorted(versions) and len(versions) == len(set(versions))
    if summary["method"] == "world_model":
        checks["counterfactual_candidates_recorded"] = len(predictions) >= 1 and all(
            r["candidate_count"] >= 1 and len(r["evaluations"]) == r["candidate_count"]
            for r in predictions)
        checks["selected_plan_links_to_simulation"] = all(
            r.get("simulation_id") is not None for r in rows(run_dir/"decisions.jsonl"))
    else:
        checks["reactive_never_calls_counterfactual_model"] = len(predictions) == 0
    if summary["scenario"] in ("mixed", "dropout"):
        releases = [r for r in orch if r["event"] == "task_released_for_takeover"]
        ownership_releases = [r for r in rows(run_dir/"environment.jsonl")
                              if r["event"] == "operation_ownership_released"]
        if releases:
            checks["failed_agent_tasks_safely_released_or_already_complete"] = all(
                any(o["task_id"] == r["task_id"] for o in ownership_releases) for r in releases)
        else:
            u1_accepted = {r["task_id"] for r in agent_logs["U1"] if r["event"] == "task_accepted"}
            completed_before_failure = {e["task_id"] for e in evidence
                                        if e["agent_id"] == "U1" and e["completed_tick"] < 75}
            checks["failed_agent_tasks_safely_released_or_already_complete"] = (
                u1_accepted == completed_before_failure and any(
                    r["event"] == "task_dispatch_rejected" and r.get("agent_id") == "U1" and
                    r.get("reason") == "agent_inactive" for r in orch))
        checks["failed_agent_did_not_complete_after_failure"] = not any(
            e["agent_id"] == "U1" and e["completed_tick"] >= 75 for e in evidence)
    if summary["scenario"] in ("mixed", "partition"):
        blocked = []
        for path in run_dir.glob("messages_*.jsonl"):
            blocked.extend(r for r in rows(path) if r.get("status") == "partition_blocked")
        checks["application_partition_blocked_real_client_requests"] = bool(blocked) and all(
            95 <= r["tick"] < 120 for r in blocked)
        checks["no_task_dispatch_accepted_during_partition"] = not any(
            r["event"] == "task_dispatch_accepted" and 95 <= r["tick"] < 120 for r in orch)
    checks["no_unhandled_service_loop_error"] = not any(
        r["event"] == "loop_error" for logs in agent_logs.values() for r in logs)
    result = {"run_dir": str(run_dir), "seed": summary["seed"], "scenario": summary["scenario"],
              "method": summary["method"], "passed": all(checks.values()), "checks": checks,
              "task_count": len(final["tasks"]), "evidence_count": len(evidence),
              "prediction_count": len(predictions), "calibration_count": len(calibrations)}
    write_json(run_dir/"verification.json", result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir")
    args = parser.parse_args()
    result = verify_run(args.run_dir)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    raise SystemExit(0 if result["passed"] else 1)
