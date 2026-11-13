import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from closed_loop_v2.common import JsonlLog, NetworkClient, free_ports, wait_health, write_json
from closed_loop_v3.a2a import A2AClient
from closed_loop_v4.run_v4 import launch
from closed_loop_v5.scenarios import load_scenario


def run_trial(seed,scenario,condition,output,max_ticks=500,sleep=.002,policy_file=None,port_start=18100):
    cwd = Path(__file__).resolve().parents[1]
    config = load_scenario(scenario)
    run_dir = Path(output)
    run_dir.mkdir(parents=True,exist_ok=False)
    ports = free_ports(10,port_start)
    env_port,mcp_port = ports[:2]
    agent_ports = ports[2:]
    agent_ids = [f"G{i}" for i in range(1,5)]+[f"U{i}" for i in range(1,5)]
    peer_ports = dict(zip(agent_ids,agent_ports))
    process_env = dict(os.environ)
    process_env["PYTHONPATH"] = str(cwd)
    processes,handles = [],[]
    snapshots = JsonlLog(run_dir/"snapshots.jsonl")
    client = NetworkClient("observer",run_dir/"observer_messages.jsonl")
    a2a = A2AClient("observer",run_dir/"observer_a2a.jsonl")
    try:
        specs = [("environment",["--port",env_port,"--seed",seed,"--scenario",scenario,"--condition",condition,"--log-dir",run_dir]),
                 ("mcp_adapter",["--port",mcp_port,"--env-port",env_port,"--log-dir",run_dir])]
        for agent_id,port in peer_ports.items():
            args = ["--agent-id",agent_id,"--port",port,"--env-port",env_port,"--mcp-port",mcp_port,
                    "--scenario",scenario,"--log-dir",run_dir]
            if policy_file: args += ["--policy-file",policy_file]
            specs.append(("agent",args))
        for module,args in specs:
            process,handle = launch(module,args,cwd,run_dir,process_env,package="closed_loop_v5",
                label=args[args.index("--agent-id")+1] if "--agent-id" in args else None)
            processes.append(process); handles.append(handle)
        for port in ports:
            if not wait_health(port,60): raise RuntimeError(f"service failed on port {port}")
        for agent_id,port in peer_ports.items():
            client.request("POST",port,"/register",{"peer_ports":peer_ports})
        global_id = None
        for tick in range(1,12):
            client.request("POST",env_port,"/step",{})
            deadline = time.time()+20
            while time.time() < deadline:
                ticks = [client.request("GET",p,"/health")["processed_tick"] for p in agent_ports]
                if min(ticks) >= tick: break
                time.sleep(.01)
            else: raise TimeoutError(f"organization barrier timeout at {tick}")
        states = {a:client.request("GET",p,"/state") for a,p in peer_ports.items()}
        globals_ = [a for a,s in states.items() if s["global_leader"] == a]
        if not globals_: raise RuntimeError("no emergent global leader")
        global_id = sorted(globals_)[0]
        mission = client.request("POST",peer_ports[global_id],"/mission",{"text":config["goal"]},timeout=600)
        final_tick = 11
        for tick in range(12,max_ticks+1):
            client.request("POST",env_port,"/step",{})
            final_tick = tick
            deadline = time.time()+600
            while time.time() < deadline:
                try:
                    ticks = [client.request("GET",p,"/health")["processed_tick"] for p in agent_ports]
                    if min(ticks) >= tick: break
                except Exception: pass
                time.sleep(.01)
            else: raise TimeoutError(f"execution barrier timeout at {tick}")
            if tick%2 == 0 or tick == 12:
                env_state = client.request("GET",env_port,"/snapshot")
                states = {a:client.request("GET",p,"/state") for a,p in peer_ports.items()}
                snapshots.write(environment=env_state,agents=states)
            env_state = client.request("GET",env_port,"/snapshot")
            global_state = client.request("GET",peer_ports[global_id],"/state")
            records = global_state["task_records"]
            if (all(o["completed"] for o in env_state["objects"]) and records and
                    all(t["status"] == "completed" for t in records)): break
            if sleep: time.sleep(sleep)
        env_state = client.request("GET",env_port,"/snapshot")
        states = {a:client.request("GET",p,"/state") for a,p in peer_ports.items()}
        global_state = states[global_id]
        records = global_state["task_records"]
        artifacts = {}
        for task in records:
            for agent_id,port in peer_ports.items():
                try:
                    record = a2a.get(port,task["id"])["task"]
                    if record.get("artifacts"): artifacts["{}:{}".format(task["id"],agent_id)] = record
                except Exception: pass
        write_json(run_dir/"a2a_final_tasks.json",artifacts)
        teams = {s["team_leader"] for s in states.values() if s["team_leader"]}
        regions = {s["region_leader"] for s in states.values() if s["region_leader"]}
        transport_rows = []
        for agent_id in agent_ids:
            path = run_dir/f"{agent_id}_transport.jsonl"
            if path.exists(): transport_rows += [json.loads(line) for line in path.open() if line.strip()]
        hops = [r for r in transport_rows if r["event"] == "a2a_physical_hop"]
        summary = {"seed":seed,"scenario":scenario,"scenario_name":config["name"],"schema_version":config.get("schema_version","legacy-normalized-dag-v1"),
            "expected_tasks":len(config["initial_tasks"])+config["object_count"]*len(config["object_workflow"]),"condition":condition,"method":"distributed_hierarchical_world_models",
            "completed":all(o["completed"] for o in env_state["objects"]) and bool(records) and all(t["status"] == "completed" for t in records),
            "ticks":final_tick,"completed_objects":sum(o["completed"] for o in env_state["objects"]),
            "total_objects":len(env_state["objects"]),"tasks":len(records),"task_counts":{
                status:sum(t["status"] == status for t in records) for status in sorted({t["status"] for t in records})},
            "emergent_global_leader":global_id,"team_leaders":sorted(teams),"region_leaders":sorted(regions),
            "team_count":len(teams),"region_count":len(regions),"physical_agent_count":8,
            "llm_calls":sum(s["llm_calls"] for s in states.values()),"llm_successes":sum(s["llm_successes"] for s in states.values()),
            "layer_simulations":{layer:sum(s["model_scopes"][layer]["simulations"] for s in states.values()) for layer in ("device","team","region","global")},
            "physical_hop_records":len(hops),"max_observed_hop_distance":max((r.get("distance",0) for r in hops),default=0),
            "communication_violations":sum(r.get("distance",0)>r.get("radius",0)+1e-6 for r in hops),
            "a2a_completed_artifacts":len(artifacts),"forecast_model":"assumed_future_model_v1",
            "forecast_model_type":"explicit_assumption_not_trained","ports":ports}
        write_json(run_dir/"summary.json",summary)
        write_json(run_dir/"final_environment.json",env_state)
        write_json(run_dir/"final_agents.json",states)
        write_json(run_dir/"final_global.json",global_state)
        write_json(run_dir/"mission_response.json",mission)
        return summary
    finally:
        for process in reversed(processes):
            if process.poll() is None: os.killpg(process.pid,signal.SIGTERM)
        for process in processes:
            try: process.wait(timeout=3)
            except subprocess.TimeoutExpired: os.killpg(process.pid,signal.SIGKILL)
        for handle in handles: handle.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed",type=int,required=True); parser.add_argument("--scenario",required=True)
    parser.add_argument("--condition",default="nominal"); parser.add_argument("--output",required=True)
    parser.add_argument("--max-ticks",type=int,default=500); parser.add_argument("--sleep",type=float,default=.002)
    parser.add_argument("--policy-file"); parser.add_argument("--port-start",type=int,default=18100)
    args = parser.parse_args()
    result = run_trial(args.seed,args.scenario,args.condition,args.output,args.max_ticks,args.sleep,args.policy_file,args.port_start)
    print(json.dumps(result,ensure_ascii=False,indent=2))
