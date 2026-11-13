import argparse
import json
import time
import urllib.request
from pathlib import Path

from closed_loop_v2.common import write_json
from closed_loop_v3.a2a import A2AClient


def request(url, payload=None, timeout=120):
    data = None if payload is None else json.dumps(payload, ensure_ascii=False).encode()
    req = urllib.request.Request(url, data=data, method="POST" if data else "GET",
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as response:
        return response.read(), response.headers.get("Content-Type", "")


def main(run_dir, existing_task_id=None):
    run = Path(run_dir)
    config = json.loads((run / "live_config.json").read_text())
    base = "http://127.0.0.1:18600"
    state, _ = request(base + "/api/state")
    initial = json.loads(state)
    html, _ = request(base + "/")
    overview, content_type = request(base + "/api/overview")
    query_body, _ = request(base + "/api/query", {"text": "查找当前可执行低空搜索的设备"}, timeout=180)
    query = json.loads(query_body)
    if existing_task_id:
        task = {"id": existing_task_id}
    else:
        task_body, _ = request(base + "/api/task", {"goal": "重新开始单街区演练，搜索并救援人员，实时反馈任务进度。"}, timeout=180)
        task = json.loads(task_body)
    history = []
    discovery_done = (run / "online_discovery_query.json").exists()
    deadline = time.time() + 600
    final = None
    while time.time() < deadline:
        body, _ = request(f"http://127.0.0.1:{config['search_port']}/tasks/{task['id']}")
        final = json.loads(body)
        if len(history) == 0 or final["progress"] != history[-1]["progress"]:
            history.append(final)
        if not discovery_done and any(t["action"] == "verify" for t in final["task_records"]):
            evidence_body, _ = request(base + "/api/query", {"query": {"object_label": "人员"}}, timeout=120)
            evidence = json.loads(evidence_body)
            if evidence["result_count"] > 0:
                discovery_done = True
                evidence["evidence_episode"] = 2
                write_json(run / "online_discovery_query.json", evidence)
                write_json(run / "discovery_query.json", evidence)
                summary = json.loads((run / "summary.json").read_text())
                summary["discovery_query_results"] = evidence["result_count"]
                summary["checks"]["discovery_has_rgb_evidence"] = True
                summary["all_checks_passed"] = all(summary["checks"].values())
                summary["discovery_evidence_episode"] = 2
                write_json(run / "summary.json", summary)
        if final["status"] == "completed":
            break
        time.sleep(1)
    if final is None:
        raise RuntimeError("no task status returned")
    a2a = A2AClient("online-validation", run / "online_a2a.jsonl")
    protocol_task = a2a.get(config["search_port"], task["id"], timeout=30)["task"]
    active_drivers = 0
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        try:
            argv = (proc / "cmdline").read_bytes().split(b"\0")
            if Path(argv[0].decode()).name in ("python", "python3", "python3.7") and b"iot_fabric.live_driver" in argv:
                active_drivers += 1
        except (OSError, PermissionError, UnicodeDecodeError):
            pass
    checks = {
        "web_service_live": initial["mode"] == "live_simulation" and active_drivers == 1,
        "four_devices_reported": len(initial["registry"]) == 4,
        "actual_png_overview": content_type.startswith("image/png") and overview.startswith(b"\x89PNG\r\n\x1a\n"),
        "no_third_party_method_names_in_ui": all(name not in html.decode().lower() for name in ["carla", "airsim", "crossfly"]),
        "natural_language_query": query["status"] == "completed" and query["result_count"] == 2 and all(r["kind"] == "aerial" for r in query["results"]),
        "second_mission_dispatched": bool(task.get("id")),
        "progress_reported": bool(history),
        "second_mission_completed": final["status"] == "completed" and final["progress"] == {"completed": 4, "total": 4},
        "a2a_task_progress": protocol_task["status"]["state"] == "TASK_STATE_COMPLETED" and protocol_task["progress"] == {"completed": 4, "total": 4},
    }
    result = {"checks": checks, "all_checks_passed": all(checks.values()), "query": query,
              "discovery_query_captured": discovery_done,
              "task": task, "progress_history": history, "a2a_final_task": protocol_task}
    write_json(run / "online_validation.json", result)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return all(checks.values())


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir")
    parser.add_argument("--task-id")
    args = parser.parse_args()
    raise SystemExit(0 if main(args.run_dir, args.task_id) else 1)
