import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from closed_loop_v2.common import JsonlLog, NetworkClient, free_ports, wait_health, write_json


def launch(module, args, cwd, log_dir, env):
    output = open(Path(log_dir) / f"process_{module}.log", "a", encoding="utf-8")
    command = [sys.executable, "-m", f"closed_loop_v2.{module}"] + [str(a) for a in args]
    process = subprocess.Popen(command, cwd=cwd, env=env, stdout=output,
                               stderr=subprocess.STDOUT, start_new_session=True)
    return process, output


def run_trial(seed, scenario, method, output, max_ticks=500, sleep=0.008):
    cwd = Path(__file__).resolve().parents[1]
    run_dir = Path(output)
    run_dir.mkdir(parents=True, exist_ok=False)
    ports = free_ports(11)
    env_port, wm_port, orch_port = ports[:3]
    agent_ports = ports[3:]
    agent_ids = [f"G{i}" for i in range(1, 5)] + [f"U{i}" for i in range(1, 5)]
    env = dict(os.environ)
    env["PYTHONPATH"] = str(cwd)
    processes = []
    handles = []
    snapshots = JsonlLog(run_dir / "snapshots.jsonl")
    runner_log = JsonlLog(run_dir / "runner.jsonl")
    client = NetworkClient("runner", run_dir / "messages_runner.jsonl")
    summary = None
    try:
        specs = [("environment", ["--port", env_port, "--seed", seed, "--scenario", scenario,
                                  "--log-dir", run_dir]),
                 ("world_model", ["--port", wm_port, "--log-dir", run_dir]),
                 ("orchestrator", ["--port", orch_port, "--env-port", env_port,
                                    "--wm-port", wm_port, "--method", method, "--log-dir", run_dir])]
        for agent_id, port in zip(agent_ids, agent_ports):
            specs.append(("executor_agent", ["--agent-id", agent_id, "--port", port,
                                              "--env-port", env_port, "--wm-port", wm_port,
                                              "--orchestrator-port", orch_port, "--log-dir", run_dir]))
        for module, args in specs:
            process, handle = launch(module, args, cwd, run_dir, env)
            processes.append(process)
            handles.append(handle)
        for port in ports:
            if not wait_health(port, 20):
                raise RuntimeError(f"service on port {port} failed to start")
        client.request("POST", orch_port, "/goal", {
            "text": "搜索整个城市区域，核验并救援所有已发现人员；通信中断时继续安全任务。",
            "area": [1000, 1000]})
        runner_log.write(event="closed_loop_started", seed=seed, scenario=scenario,
                         method=method, ports=ports)
        final_tick = 0
        for tick in range(1, max_ticks+1):
            client.request("POST", env_port, "/step", {})
            final_tick = tick
            deadline = time.time()+2
            while time.time() < deadline:
                try:
                    agent_ticks = [client.request("GET", p, "/health")["processed_tick"] for p in agent_ports]
                    orch_tick = client.request("GET", orch_port, "/health")["processed_tick"]
                    if min(agent_ticks + [orch_tick]) >= tick:
                        break
                except Exception:
                    pass
                time.sleep(0.004)
            else:
                runner_log.write(event="tick_barrier_timeout", tick=tick)
            env_state = client.request("GET", env_port, "/snapshot")
            orch_state = client.request("GET", orch_port, "/state")
            if tick % 2 == 0 or tick == 1:
                wm_state = client.request("GET", wm_port, "/snapshot")
                snapshots.write(environment=env_state, orchestrator=orch_state,
                                world_model={k: wm_state[k] for k in
                                             ("state_version", "model_version", "speed", "calibration_count",
                                              "simulation_count")})
            all_rescued = all(p["rescued"] for p in env_state["persons"])
            all_tasks_done = all(t["status"] == "completed" for t in orch_state["tasks"])
            if all_rescued and all_tasks_done:
                runner_log.write(event="mission_completed", tick=tick)
                break
            if sleep:
                time.sleep(sleep)
        env_state = client.request("GET", env_port, "/snapshot")
        orch_state = client.request("GET", orch_port, "/state")
        wm_state = client.request("GET", wm_port, "/snapshot")
        summary = {"seed": seed, "scenario": scenario, "method": method,
                   "completed": all(p["rescued"] for p in env_state["persons"]) and
                                all(t["status"] == "completed" for t in orch_state["tasks"]),
                   "ticks": final_tick, "rescued": sum(p["rescued"] for p in env_state["persons"]),
                   "total_persons": len(env_state["persons"]),
                   "task_counts": orch_state["task_counts"],
                   "decision_count": orch_state["decision_count"],
                   "replan_count": orch_state["replan_count"],
                   "takeover_count": orch_state["takeover_count"],
                   "counterfactual_simulations": wm_state["simulation_count"],
                   "model_version": wm_state["model_version"],
                   "calibration_count": wm_state["calibration_count"],
                   "calibrated_speed": wm_state["speed"],
                   "mean_absolute_speed_error": wm_state["mean_absolute_speed_error"],
                   "known_persons": len(orch_state["known_persons"]),
                   "ports": ports}
        write_json(run_dir / "summary.json", summary)
        write_json(run_dir / "final_environment.json", env_state)
        write_json(run_dir / "final_orchestrator.json", orch_state)
        write_json(run_dir / "final_world_model.json", wm_state)
        return summary
    finally:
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
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--scenario", default="nominal")
    parser.add_argument("--method", choices=["world_model", "reactive"], required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--max-ticks", type=int, default=500)
    parser.add_argument("--sleep", type=float, default=0.008)
    args = parser.parse_args()
    result = run_trial(args.seed, args.scenario, args.method, args.output,
                       args.max_ticks, args.sleep)
    print(json.dumps(result, ensure_ascii=False, indent=2))
