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
from closed_loop_v4.scenarios import load_scenario


def launch(module,args,cwd,log_dir,env,label=None,package="closed_loop_v4"):
    handle = open(Path(log_dir)/f"process_{label or module}.log","a",encoding="utf-8")
    command = [env.get("PYTHON_EXECUTABLE", sys.executable),"-u","-m",f"{package}.{module}"]+[str(a) for a in args]
    process = subprocess.Popen(command,cwd=cwd,env=env,stdout=handle,stderr=subprocess.STDOUT,
                               start_new_session=True)
    return process,handle


def run_trial(seed,scenario,condition,method,output,max_ticks=400,sleep=.002):
    cwd = Path(__file__).resolve().parents[1]
    config = load_scenario(scenario)
    run_dir = Path(output)
    run_dir.mkdir(parents=True,exist_ok=False)
    ports = free_ports(13)
    env_port,forecast_port,mcp_port,planner_port,orch_port = ports[:5]
    agent_ports = ports[5:]
    agent_ids = [f"G{i}" for i in range(1,5)]+[f"U{i}" for i in range(1,5)]
    process_env = dict(os.environ)
    process_env["PYTHONPATH"] = str(cwd)
    processes,handles = [],[]
    snapshots = JsonlLog(run_dir/"snapshots.jsonl")
    client = NetworkClient("runner",run_dir/"messages_runner.jsonl")
    a2a = A2AClient("runner",run_dir/"a2a_calls_runner.jsonl")
    try:
        specs = [("environment",["--port",env_port,"--seed",seed,"--scenario",scenario,"--condition",condition,"--log-dir",run_dir]),
                 ("forecast",["--port",forecast_port,"--scenario",scenario,"--log-dir",run_dir]),
                 ("mcp_adapter",["--port",mcp_port,"--env-port",env_port,"--forecast-port",forecast_port,"--log-dir",run_dir]),
                 ("planner",["--port",planner_port,"--log-dir",run_dir]),
                 ("orchestrator",["--port",orch_port,"--env-port",env_port,"--mcp-port",mcp_port,
                                   "--planner-port",planner_port,"--scenario",scenario,"--method",method,"--log-dir",run_dir])]
        for agent_id,port in zip(agent_ids,agent_ports):
            specs.append(("executor",["--agent-id",agent_id,"--port",port,"--env-port",env_port,
                "--mcp-port",mcp_port,"--orchestrator-port",orch_port,"--log-dir",run_dir]))
        for spec in specs:
            package = "closed_loop_v3" if spec[0] in ("mcp_adapter","planner") else "closed_loop_v4"
            process,handle = launch(spec[0],spec[1],cwd,run_dir,process_env,package=package,
                                    label=spec[1][spec[1].index("--agent-id")+1] if "--agent-id" in spec[1] else None)
            processes.append(process); handles.append(handle)
        for port in ports:
            if not wait_health(port,60):
                raise RuntimeError(f"service failed on port {port}")
        for agent_id,port in zip(agent_ids,agent_ports):
            kind = "ground" if agent_id.startswith("G") else "aerial"
            capabilities = config[kind+"_actions"]
            client.request("POST",port,"/register",{"capabilities":capabilities})
            client.request("POST",orch_port,"/register",{"agent_id":agent_id,"port":port,
                           "kind":kind,"capabilities":capabilities})
        client.request("POST",orch_port,"/goal",{"text":config["goal"],"planner_port":planner_port})
        final_tick = 0
        for tick in range(1,max_ticks+1):
            client.request("POST",env_port,"/step",{})
            final_tick = tick
            deadline = time.time()+2
            while time.time() < deadline:
                try:
                    ticks = [client.request("GET",p,"/health")["processed_tick"] for p in agent_ports]
                    orch_tick = client.request("GET",orch_port,"/health")["processed_tick"]
                    if min(ticks+[orch_tick]) >= tick:
                        break
                except Exception:
                    pass
                time.sleep(.004)
            env_state = client.request("GET",env_port,"/snapshot")
            orch_state = client.request("GET",orch_port,"/state")
            if tick%2 == 0 or tick == 1:
                forecast = client.request("GET",forecast_port,"/snapshot")
                snapshots.write(environment=env_state,orchestrator=orch_state,forecast=forecast)
            if (all(o["completed"] for o in env_state["objects"]) and orch_state["tasks"] and
                    all(t["status"] == "completed" for t in orch_state["tasks"])):
                break
            if sleep:
                time.sleep(sleep)
        env_state = client.request("GET",env_port,"/snapshot")
        orch_state = client.request("GET",orch_port,"/state")
        forecast = client.request("GET",forecast_port,"/snapshot")
        a2a_records = {}
        for task in orch_state["tasks"]:
            agent_id = task.get("completion_agent") or task.get("assigned_agent")
            if agent_id:
                a2a_records[task["id"]] = a2a.get(agent_ports[agent_ids.index(agent_id)],task["id"])
        write_json(run_dir/"a2a_final_tasks.json",a2a_records)
        summary = {"seed":seed,"scenario":scenario,"condition":condition,"method":method,
            "completed":all(o["completed"] for o in env_state["objects"]) and all(t["status"] == "completed" for t in orch_state["tasks"]),
            "ticks":final_tick,"completed_objects":sum(o["completed"] for o in env_state["objects"]),
            "total_objects":len(env_state["objects"]),"tasks":len(orch_state["tasks"]),
            "task_counts":orch_state["task_counts"],"planner_mode":orch_state["planner"]["planner_mode"],
            "kimi_status":orch_state["planner"]["kimi_status"],"decision_count":orch_state["decision_count"],
            "takeover_count":orch_state["takeover_count"],"forecast_model":forecast["model_id"],
            "forecast_model_type":forecast["model_type"],"counterfactual_simulations":forecast["simulations"],
            "model_version":forecast["model_version"],"calibrated_speed":forecast["speed"],
            "a2a_final_task_count":len(a2a_records),"ports":ports}
        write_json(run_dir/"summary.json",summary)
        write_json(run_dir/"final_environment.json",env_state)
        write_json(run_dir/"final_orchestrator.json",orch_state)
        write_json(run_dir/"final_forecast.json",forecast)
        return summary
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGTERM)
        for process in processes:
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL)
        for handle in handles:
            handle.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed",type=int,required=True)
    parser.add_argument("--scenario",required=True)
    parser.add_argument("--condition",default="nominal")
    parser.add_argument("--method",choices=["world_model","reactive"],required=True)
    parser.add_argument("--output",required=True)
    parser.add_argument("--max-ticks",type=int,default=400)
    parser.add_argument("--sleep",type=float,default=.002)
    args = parser.parse_args()
    result = run_trial(args.seed,args.scenario,args.condition,args.method,args.output,args.max_ticks,args.sleep)
    print(json.dumps(result,ensure_ascii=False,indent=2))
