import argparse
import csv
import hashlib
import json
from pathlib import Path

from closed_loop_v2.common import write_json


def verify(run_dir):
    run = Path(run_dir)
    summary = json.loads((run / "summary.json").read_text())
    environment = json.loads((run / "final_environment.json").read_text())
    agents = json.loads((run / "final_agents.json").read_text())
    manifest = json.loads((run / "simulation_manifest.json").read_text())
    coordinator = agents[summary["coordinator"]]
    records = coordinator["task_records"]
    queries = json.loads((run / "search_queries.json").read_text())
    discovery_path = run / "discovery_query.json"
    discovery = json.loads(discovery_path.read_text()) if discovery_path.exists() else {"results": []}
    model_events = []
    hops = []
    completions = []
    for path in run.glob("[GU][0-9]*.jsonl"):
        if "transport" in path.name:
            hops += [json.loads(line) for line in path.read_text().splitlines() if '"a2a_physical_hop"' in line]
        else:
            model_events += [json.loads(line) for line in path.read_text().splitlines() if '"llm_decision"' in line]
    for line in (run / "environment.jsonl").read_text().splitlines():
        event = json.loads(line)
        if event.get("event") == "environment_task_completed":
            completions.append(event)
    evidence = [r["camera_evidence"] for r in discovery["results"] if "camera_evidence" in r]
    image_checks = []
    for item in evidence:
        path = Path(item["image_path"])
        image_checks.append(path.exists() and path.read_bytes().startswith(b"\x89PNG\r\n\x1a\n") and item.get("frame", 0) > 0)
    snapshots = [json.loads(line) for line in (run / "snapshots.jsonl").read_text().splitlines()]
    motion = {agent_id: set() for agent_id in agents}
    for snapshot in snapshots:
        for agent in snapshot["environment"]["agents"]:
            motion[agent["id"]].add((round(agent["x"], 1), round(agent["y"], 1)))
    active_environments = 0
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        try:
            argv = (proc / "cmdline").read_bytes().split(b"\0")
            if Path(argv[0].decode()).name in ("python", "python3", "python3.7") and b"closed_loop_v6.city_environment" in argv:
                active_environments += 1
        except (OSError, PermissionError, UnicodeDecodeError):
            pass
    checks = {
        "declared_checks_pass": summary["all_checks_passed"],
        "single_active_environment": active_environments == 1,
        "one_person_rescued": summary.get("completed_objects") == 1 and summary.get("total_objects") == 1,
        "four_tasks_completed": len(records) == 4 and all(t["status"] == "completed" for t in records),
        "completed_flag": summary.get("completed") is True,
        "four_distinct_device_agents": len(agents) == 4 and sum(a["role"] == "ground_agent" for a in manifest["actors"]) == 2 and sum(a["role"] == "aerial_agent" for a in manifest["actors"]) == 2,
        "one_simulated_person": sum(a["role"] == "simulated_person" for a in manifest["actors"]) == 1,
        "small_scene_extent": manifest["effective_grid_side_m"] <= 120,
        "ground_road_control": manifest["ground_control"] == "carla_vehicle_pure_pursuit_road_paths",
        "aerial_boundary_explicit": manifest["aerial_control"] == "kinematic_camera_agent_no_rotor_dynamics",
        "initial_target_not_globally_known": queries[1]["result_count"] == 0,
        "discovery_after_search": discovery.get("result_count", 0) > 0,
        "real_rgb_evidence": bool(image_checks) and all(image_checks),
        "real_model_decisions": len([e for e in model_events if e["status"] == "success" and e.get("model") == "local-kimi-code-cli"]) >= 4,
        "four_environment_completions": len({event["task_id"] for event in completions}) == 4,
        "rescue_by_ground": next(t for t in records if t["action"] == "rescue").get("completion_agent", "").startswith("G"),
        "rescue_after_verify": next(t for t in records if t["action"] == "rescue").get("completed_tick", -1) >= next(t for t in records if t["action"] == "verify")["completed_tick"],
        "ground_motion_observed": any(len(points) > 1 for agent_id, points in motion.items() if agent_id.startswith("G")),
        "aerial_motion_observed": any(len(points) > 1 for agent_id, points in motion.items() if agent_id.startswith("U")),
        "physical_hops_bounded": bool(hops) and all(h.get("distance", 0) <= h.get("radius", 0) + 1e-6 for h in hops),
        "all_layers_preplay": all(sum(a["model_scopes"][layer]["simulations"] for a in agents.values()) > 0 for layer in ("device", "team", "region", "global")),
        "real_rendered_frames": len(list((run / "frames").glob("city_*.png"))) >= 3,
    }
    write_json(run / "validation.json", {"checks": checks, "all_checks_passed": all(checks.values()),
        "scope": "single_seed_small_city_closed_loop", "aerial_model": "kinematic_no_rotor_dynamics",
        "target_perception": "local_simulator_truth_with_rgb_evidence_not_learned_detection"})
    with (run / "task_evidence.csv").open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=["task_id", "action", "status", "assigned_region", "completion_agent", "created_tick", "completed_tick", "depends_on"])
        writer.writeheader()
        for task in records:
            writer.writerow({"task_id": task["id"], "action": task["action"], "status": task["status"],
                "assigned_region": task.get("region_id"), "completion_agent": task.get("completion_agent"),
                "created_tick": task.get("created_tick"), "completed_tick": task.get("completed_tick"),
                "depends_on": ";".join(task.get("depends_on", []))})
    with (run / "camera_evidence.csv").open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=["agent_id", "frame", "sha256", "image_path", "evidence_type"])
        writer.writeheader()
        for result in discovery["results"]:
            item = result.get("camera_evidence")
            if item:
                path = Path(item["image_path"])
                writer.writerow({"agent_id": result["agent_id"], "frame": item.get("frame"),
                    "sha256": hashlib.sha256(path.read_bytes()).hexdigest(), "image_path": str(path),
                    "evidence_type": item["evidence_type"]})
    with (run / "experiment_summary.csv").open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(["scenario", "agents", "objects_completed", "tasks_completed", "ticks", "real_model_decisions", "query_devices", "discovery_devices", "all_checks_passed"])
        writer.writerow(["single_block_search_rescue", len(agents), summary.get("completed_objects"), len(records),
            summary["ticks"], len([e for e in model_events if e["status"] == "success"]), queries[0]["result_count"],
            discovery.get("result_count", 0), all(checks.values())])
    print(json.dumps({"run_dir": str(run), "all_checks_passed": all(checks.values()), "checks": checks}, ensure_ascii=False, indent=2))
    return all(checks.values())


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir")
    args = parser.parse_args()
    raise SystemExit(0 if verify(args.run_dir) else 1)
