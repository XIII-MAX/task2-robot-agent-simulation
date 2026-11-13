import argparse
import json
import os
import signal
import subprocess
import time
from pathlib import Path

from closed_loop_v2.common import JsonlLog, NetworkClient, free_ports, wait_health, write_json
from closed_loop_v3.a2a import A2AClient, message
from closed_loop_v3.mcp_adapter import MCPClient
from closed_loop_v4.run_v4 import launch
from closed_loop_v5.scenarios import load_scenario
from iot_fabric.protocol import validate_query


def wait_ticks(client, ports, tick, timeout=60):
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            if min(client.request("GET", p, "/health")["processed_tick"] for p in ports) >= tick:
                return
        except Exception:
            pass
        time.sleep(.01)
    raise TimeoutError(f"agent barrier timeout at {tick}")


def run(seed, scenario, output, max_ticks=500, query_only=False, backend="generic", port_start=19100, keep_alive=False):
    cwd = Path(__file__).resolve().parents[1]
    config = load_scenario(scenario)
    if backend == "carla":
        for proc in Path("/proc").iterdir():
            if not proc.name.isdigit():
                continue
            try:
                argv = (proc / "cmdline").read_bytes().split(b"\0")
                if Path(argv[0].decode()).name in ("python", "python3", "python3.7") and b"closed_loop_v6.city_environment" in argv:
                    raise RuntimeError("another city environment is still active")
            except (OSError, PermissionError, UnicodeDecodeError):
                pass
    run_dir = Path(output)
    run_dir.mkdir(parents=True, exist_ok=False)
    agent_count = config.get("ground_count", 4) + config.get("aerial_count", 4)
    ports = free_ports(4 + agent_count, port_start)
    env_port, mcp_port, iot_mcp_port, search_port = ports[:4]
    agent_ids = [f"G{i}" for i in range(1, config.get("ground_count", 4) + 1)] + [f"U{i}" for i in range(1, config.get("aerial_count", 4) + 1)]
    peer_ports = dict(zip(agent_ids, ports[4:]))
    process_env = dict(os.environ)
    process_env.update(PYTHONPATH=str(cwd), IOT_SEARCH_PORT=str(search_port))
    if backend == "carla":
        process_env["PYTHON_EXECUTABLE"] = "/tmp/world-sim-cache/python37/bin/python"
    processes, handles = [], []
    client = NetworkClient("observer", run_dir / "observer.jsonl")
    snapshots = JsonlLog(run_dir / "snapshots.jsonl")
    try:
        specs = [("city_environment" if backend == "carla" else "environment", ["--port", env_port, "--seed", seed, "--scenario", scenario,
                    "--condition", "nominal", "--log-dir", run_dir, "--backend", backend], "closed_loop_v6"),
                 ("mcp_search_adapter", ["--port", mcp_port, "--env-port", env_port, "--log-dir", run_dir], "closed_loop_v6")]
        for agent_id, port in peer_ports.items():
            specs.append(("search_enabled_agent", ["--agent-id", agent_id, "--port", port,
                "--env-port", env_port, "--mcp-port", mcp_port, "--scenario", scenario,
                "--log-dir", run_dir], "closed_loop_v6"))
        for module, args, package in specs:
            process, handle = launch(module, args, cwd, run_dir, process_env, package=package)
            processes.append(process)
            handles.append(handle)
            if module in ("environment", "city_environment") and not wait_health(env_port, 180 if backend == "carla" else 60):
                raise RuntimeError("environment failed to initialize")
        if not wait_health(env_port, 180):
            raise RuntimeError("city environment failed to initialize")
        if backend == "carla":
            scenario = client.request("GET", env_port, "/resolved_scenario")["path"]
            client.request("POST", env_port, "/capture_overview", {}, timeout=60)
        for port in [mcp_port] + list(peer_ports.values()):
            if not wait_health(port, 90):
                raise RuntimeError(f"service failed on port {port}")
        for port in peer_ports.values():
            client.request("POST", port, "/register", {"peer_ports": peer_ports})
        for tick in range(1, 12):
            client.request("POST", env_port, "/step", {})
            wait_ticks(client, list(peer_ports.values()), tick)
        states = {a: client.request("GET", p, "/state") for a, p in peer_ports.items()}
        global_id = sorted(a for a, s in states.items() if s["global_leader"] == a)[0]
        for module, args, package in [
            ("search_agent", ["--port", search_port, "--coordinator-port", peer_ports[global_id],
                              "--log-dir", run_dir], "iot_fabric"),
            ("mcp_gateway", ["--port", iot_mcp_port, "--search-port", search_port,
                              "--log-dir", run_dir], "iot_fabric")]:
            process, handle = launch(module, args, cwd, run_dir, process_env, package=package)
            processes.append(process)
            handles.append(handle)
        for port in [search_port, iot_mcp_port]:
            if not wait_health(port, 30):
                raise RuntimeError(f"search service failed on port {port}")
        a2a = A2AClient("validation", run_dir / "search_a2a.jsonl")
        card = a2a.card(search_port)
        queries = []
        for spec in [validate_query({"capability": "search"}, "validation-capability"),
                     validate_query({"object_label": config["object_label"]}, "validation-local-object"),
                     validate_query({"capability": "not_a_real_skill"}, "validation-empty")]:
            spec["query_id"] = "Q-" + spec["query_id"]
            result = a2a.call(search_port, "SendMessage", {"message": message(data={"intent": "search", "query": spec})}, timeout=120)
            queries.append(result["message"]["parts"][0]["data"])
        mcp = MCPClient("validation", iot_mcp_port, run_dir / "iot_mcp_calls.jsonl")
        discovered = mcp.call("server/discover")
        tools = mcp.call("tools/list")
        mcp_result = mcp.tool("iot_query", {"query": {"capability": "search", "kind": "aerial"}})
        write_json(run_dir / "search_queries.json", queries)
        write_json(run_dir / "mcp_search_result.json", mcp_result)
        mission = None
        discovery_query = None
        if not query_only:
            mission = client.request("POST", peer_ports[global_id], "/mission", {"text": config["goal"]}, timeout=600)
        final_tick = 11
        for tick in range(12, max_ticks + 1):
            if query_only:
                break
            client.request("POST", env_port, "/step", {})
            wait_ticks(client, list(peer_ports.values()), tick, 600)
            final_tick = tick
            if backend == "carla":
                snapshots.write(environment=client.request("GET", env_port, "/snapshot"),
                                agents={a: client.request("GET", p, "/state") for a, p in peer_ports.items()})
            env_state = client.request("GET", env_port, "/snapshot")
            global_state = client.request("GET", peer_ports[global_id], "/state")
            if backend == "carla" and discovery_query is None and global_state["known_objects"]:
                try:
                    discovery_query = client.request("POST", search_port, "/queries", {"query": {"object_label": config["object_label"]}}, timeout=120)
                except Exception as exc:
                    discovery_query = {"error": str(exc), "results": [], "result_count": 0}
                write_json(run_dir / "discovery_query.json", discovery_query)
            if (all(o["completed"] for o in env_state["objects"]) and global_state["task_records"] and
                    all(t["status"] == "completed" for t in global_state["task_records"])):
                break
        env_state = client.request("GET", env_port, "/snapshot")
        states = {a: client.request("GET", p, "/state") for a, p in peer_ports.items()}
        local_result = queries[1]
        checks = {
            "a2a_search_card": card["name"] == "智联网搜索与调度Agent",
            "capability_query_returns_devices": queries[0]["result_count"] > 0,
            "all_expected_devices_respond": all(q["status"] == "completed" for q in queries),
            "no_global_object_leak": all(o["id"] in {obj["id"] for obj in next(s for s in states.values() if s["agent_id"] == r["agent_id"])["known_objects"]}
                for r in local_result["results"] for o in r["objects"]),
            "empty_query_is_empty": queries[2]["result_count"] == 0,
            "mcp_discovery": discovered["serverInfo"]["name"] == "iot-search-gateway",
            "mcp_tools": {t["name"] for t in tools["tools"]} == {"iot_discover", "iot_query", "iot_dispatch"},
            "mcp_aerial_query": all(r["kind"] == "aerial" for r in mcp_result["results"]),
            "observations_timestamped": all("tick" in r and "position" in r for q in queries for r in q["results"]),
            "rgb_evidence_when_city": backend != "carla" or all("camera_evidence" in r and Path(r["camera_evidence"]["image_path"]).exists() for r in local_result["results"]),
            "discovery_has_rgb_evidence": backend != "carla" or query_only or (discovery_query is not None and discovery_query["result_count"] > 0 and all("camera_evidence" in r for r in discovery_query["results"])),
        }
        summary = {"seed": seed, "scenario": scenario, "backend": backend, "query_only": query_only,
                   "checks": checks, "all_checks_passed": all(checks.values()),
                   "queries": [{"query_id": q["query_id"], "status": q["status"], "result_count": q["result_count"],
                                "responses": len(q["responding_devices"])} for q in queries],
                   "mcp_result_count": mcp_result["result_count"], "ports": ports, "coordinator": global_id,
                   "ticks": final_tick}
        if mission:
            records = states[global_id]["task_records"]
            summary["discovery_query_results"] = discovery_query["result_count"] if discovery_query else 0
            summary.update(completed=all(o["completed"] for o in env_state["objects"]) and
                           bool(records) and all(t["status"] == "completed" for t in records),
                           completed_objects=sum(o["completed"] for o in env_state["objects"]),
                           total_objects=len(env_state["objects"]), tasks=len(records),
                           llm_calls=sum(s["llm_calls"] for s in states.values()))
        write_json(run_dir / "summary.json", summary)
        write_json(run_dir / "final_environment.json", env_state)
        write_json(run_dir / "final_agents.json", states)
        return summary
    finally:
        if keep_alive:
            write_json(run_dir / "process_manifest.json", {"pids": [p.pid for p in processes], "ports": ports,
                       "coordinator_port": peer_ports[global_id], "search_port": search_port, "env_port": env_port})
            for handle in handles:
                handle.close()
        else:
            if backend == "carla":
                try:
                    client.request("POST", env_port, "/close", {})
                except Exception:
                    pass
            for process in reversed(processes):
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGTERM)
            for process in processes:
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
            for handle in handles:
                handle.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, default=6101)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--max-ticks", type=int, default=500)
    parser.add_argument("--query-only", action="store_true")
    parser.add_argument("--backend", default="generic")
    parser.add_argument("--port-start", type=int, default=19100)
    parser.add_argument("--keep-alive", action="store_true")
    args = parser.parse_args()
    print(json.dumps(run(args.seed, args.scenario, args.output, args.max_ticks,
                         args.query_only, args.backend, args.port_start, args.keep_alive), ensure_ascii=False, indent=2))
