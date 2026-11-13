import argparse
import math
import threading
import time

from closed_loop_v2.common import JsonlLog, NetworkClient, start_http_server
from closed_loop_v3.a2a import A2AClient
from closed_loop_v3.mcp_adapter import MCPClient
from closed_loop_v3.scenarios import load_scenario


class GeneralOrchestrator:
    def __init__(self,port,env_port,mcp_port,planner_port,scenario_name,method,log_dir):
        self.port = port
        self.env_port = env_port
        self.scenario = load_scenario(scenario_name)
        self.method = method
        self.log = JsonlLog(f"{log_dir}/orchestrator.jsonl")
        self.decision_log = JsonlLog(f"{log_dir}/decisions.jsonl")
        self.lock = threading.RLock()
        self.tick = 0
        self.processed_tick = 0
        self.goal = None
        self.planner = None
        self.agents = {}
        self.agent_ports = {}
        self.agent_cards = {}
        self.tasks = {}
        self.known_objects = {}
        self.evidence = set()
        self.partition = False
        self.last_plan_tick = -10
        self.needs_plan = False
        self.decision_count = 0
        self.takeover_count = 0
        self.last_decision = None
        self.env = NetworkClient("orchestrator",f"{log_dir}/messages_orchestrator.jsonl",tick_source=lambda:self.tick)
        self.planner_client = NetworkClient("orchestrator",f"{log_dir}/messages_orchestrator.jsonl",
                                            tick_source=lambda:self.tick)
        self.mcp = MCPClient("orchestrator",mcp_port,f"{log_dir}/mcp_calls_orchestrator.jsonl",
                             partition_source=lambda:self.partition)
        self.a2a = A2AClient("orchestrator",f"{log_dir}/a2a_calls_orchestrator.jsonl",
                             partition_source=lambda:self.partition)

    def handle(self,method,path,payload):
        with self.lock:
            if path == "/health":
                return 200,{"ok":True,"tick":self.tick,"processed_tick":self.processed_tick,
                            "agents":len(self.agents)}
            if path == "/goal" and method == "POST":
                self.goal = payload.get("text",self.scenario["goal"])
                self.planner = self.planner_client.request("POST",payload["planner_port"],"/plan",{
                    "scenario":self.scenario,"goal":self.goal})
                self.create_initial_tasks()
                self.needs_plan = True
                self.log.write(event="goal_understood",tick=self.tick,goal=self.goal,planner=self.planner)
                return 200,{"accepted":True,"planner":self.planner}
            if path == "/register" and method == "POST":
                agent_id = payload["agent_id"]
                self.agent_ports[agent_id] = payload["port"]
                self.agents[agent_id] = {"id":agent_id,"kind":payload["kind"],"active":True,
                                         "capabilities":payload["capabilities"]}
                self.agent_cards[agent_id] = self.a2a.card(payload["port"])
                self.needs_plan = True
                return 200,{"ok":True}
            if path == "/status" and method == "POST":
                self.receive_status(payload)
                return 200,{"ok":True}
            if path == "/evidence" and method == "POST":
                return 200,self.receive_evidence(payload)
            if path == "/state":
                counts = {}
                for task in self.tasks.values():
                    counts[task["status"]] = counts.get(task["status"],0)+1
                return 200,{"tick":self.tick,"goal":self.goal,"planner":self.planner,
                    "scenario":self.scenario["scenario_id"],"agents":list(self.agents.values()),
                    "tasks":list(self.tasks.values()),"known_objects":list(self.known_objects.values()),
                    "task_counts":counts,"decision_count":self.decision_count,"takeover_count":self.takeover_count,
                    "last_decision":self.last_decision,"method":self.method}
            return 404,{"error":"not_found"}

    def register_task(self,task):
        self.tasks[task["id"]] = task
        self.mcp.tool("scene_register_task",{"task":task})
        self.needs_plan = True

    def create_initial_tasks(self):
        for row in range(4):
            for col in range(2):
                index = row*2+col
                cx,cy = 250+500*col,125+250*row
                task = {"id":f"S{index+1}","action":self.planner["initial_action"],"target":[cx,cy],
                    "waypoints":[[cx-125,cy-65],[cx+125,cy-65],[cx-125,cy+65],[cx+125,cy+65]],
                    "depends_on":[],"status":"pending","version":1,"assigned_agent":None,
                    "created_tick":0,"priority":1}
                self.register_task(task)

    def receive_status(self,payload):
        agent_id = payload["agent"]["id"]
        previous = self.agents.get(agent_id,{})
        was_active = previous.get("active",True)
        self.agents[agent_id] = {**payload["agent"],"current_task":payload["current_task"],
            "status":payload["status"],"last_tick":payload["tick"],"pending_evidence":payload["pending_evidence"]}
        if was_active and not payload["agent"]["active"]:
            self.release_agent_tasks(agent_id,"agent_failed")
            self.needs_plan = True
        for obj in payload["known_objects"]:
            if obj["id"] not in self.known_objects:
                self.known_objects[obj["id"]] = dict(obj)
                action = self.planner["chain"][0]
                task = {"id":f"{action}-{obj['id']}","action":action,"target":[obj["x"],obj["y"]],
                    "object_id":obj["id"],"depends_on":[],"status":"pending","version":1,
                    "assigned_agent":None,"created_tick":self.tick,"priority":3}
                self.register_task(task)
                self.log.write(event="object_reported_and_task_created",tick=payload["tick"],
                               orchestrator_tick=self.tick,object_id=obj["id"],source_agent=agent_id,task_id=task["id"])
        if payload["current_task"] is None and payload["pending_evidence"] == 0:
            for task in self.tasks.values():
                if (task["status"] == "assigned" and task["assigned_agent"] == agent_id and
                        self.tick-task.get("assigned_tick",self.tick) > 20):
                    self.release_task(task,"execution_timeout")
                    self.needs_plan = True

    def receive_evidence(self,evidence):
        if evidence["evidence_id"] in self.evidence:
            return {"accepted":True,"duplicate":True}
        task = self.tasks.get(evidence["task_id"])
        if not task:
            return {"accepted":False,"reason":"unknown_task"}
        self.evidence.add(evidence["evidence_id"])
        task["status"] = "completed"
        task["completed_tick"] = evidence["completed_tick"]
        task["completion_agent"] = evidence["agent_id"]
        self.log.write(event="completion_evidence_accepted",**evidence)
        if evidence.get("object_id") and evidence["action"] in self.planner["chain"]:
            index = self.planner["chain"].index(evidence["action"])
            if index+1 < len(self.planner["chain"]):
                action = self.planner["chain"][index+1]
                object_id = evidence["object_id"]
                next_task = {"id":f"{action}-{object_id}","action":action,"target":list(task["target"]),
                    "object_id":object_id,"depends_on":[task["id"]],"status":"pending","version":1,
                    "assigned_agent":None,"created_tick":self.tick,"priority":4}
                self.register_task(next_task)
                self.log.write(event="dependency_satisfied_next_task_created",tick=self.tick,
                               object_id=object_id,depends_on=task["id"],task_id=next_task["id"])
        self.needs_plan = True
        return {"accepted":True}

    def release_agent_tasks(self,agent_id,reason):
        for task in self.tasks.values():
            if task["status"] == "assigned" and task["assigned_agent"] == agent_id:
                self.release_task(task,reason)

    def release_task(self,task,reason):
        old_agent = task["assigned_agent"]
        self.mcp.tool("scene_release_task",{"task_id":task["id"],"reason":reason})
        if old_agent in self.agent_ports:
            try:
                self.a2a.cancel(self.agent_ports[old_agent],task["id"])
            except Exception:
                pass
        task["status"] = "pending"
        task["assigned_agent"] = None
        task["version"] += 1
        self.takeover_count += 1
        self.log.write(event="task_released_for_takeover",tick=self.tick,task_id=task["id"],
                       previous_agent=old_agent,reason=reason,version=task["version"])

    def idle_agents(self):
        return [a for a in self.agents.values() if a.get("active") and not a.get("current_task")
                and not a.get("pending_evidence")]

    def candidates(self,tasks,agents):
        strategies = self.planner["candidate_strategies"]
        candidates = []
        seen = set()
        for variant in range(max(1,len(strategies)*2)):
            strategy = strategies[variant%len(strategies)]
            assignments = {}
            available = dict((a["id"],a) for a in agents)
            ordered = sorted(tasks,key=lambda t:(-t["priority"],t["id"]),reverse=bool(variant%2))
            for task in ordered:
                feasible = [a for a in available.values() if task["action"] in a["capabilities"]]
                if not feasible:
                    continue
                def cost(agent):
                    distance = math.hypot(agent["x"]-task["target"][0],agent["y"]-task["target"][1])
                    bias = 0
                    if strategy == "type_fit":
                        bias = -60 if (task["action"] == "search" and agent["kind"] == "aerial") else 0
                    elif strategy == "energy":
                        bias = -agent.get("energy",0)*.6
                    elif strategy == "balanced":
                        bias = ((variant+1)*31+sum(map(ord,agent["id"]+task["id"]))%37)
                    return distance+bias
                chosen = min(feasible,key=lambda a:(cost(a),a["id"]))
                assignments[task["id"]] = chosen["id"]
                del available[chosen["id"]]
            key = tuple(sorted(assignments.items()))
            if assignments and key not in seen:
                seen.add(key)
                candidates.append({"id":f"C{len(candidates)+1}","strategy":strategy,"assignments":assignments})
        return candidates

    def reactive(self,candidates,tasks):
        task_map = {t["id"]:t for t in tasks}
        results = []
        for candidate in candidates:
            distance = sum(math.hypot(self.agents[a]["x"]-task_map[t]["target"][0],
                                      self.agents[a]["y"]-task_map[t]["target"][1])
                           for t,a in candidate["assignments"].items())
            results.append({"candidate_id":candidate["id"],"score":distance,
                            "assignments":candidate["assignments"],"current_distance":distance})
        return sorted(results,key=lambda e:e["score"])

    def plan(self):
        pending = [t for t in self.tasks.values() if t["status"] == "pending"]
        idle = self.idle_agents()
        if not pending or not idle:
            return
        candidates = self.candidates(pending,idle)
        if not candidates:
            return
        if self.method == "world_model":
            result = self.mcp.tool("forecast_simulate",{"tick":self.tick,"tasks":pending,"candidates":candidates})
            evaluations = result["evaluations"]
            simulation_id = result["simulation_id"]
            model_version = result["model_version"]
            reason = "MCP_assumed_forecast_counterfactual"
        else:
            evaluations = self.reactive(candidates,pending)
            simulation_id = model_version = None
            reason = "current_state_distance_only"
        selected = evaluations[0]
        task_map = {t["id"]:t for t in pending}
        dispatched = []
        self.decision_count += 1
        for task_id,agent_id in selected["assignments"].items():
            task = task_map[task_id]
            if task["action"] not in self.agents[agent_id]["capabilities"]:
                continue
            try:
                response = self.a2a.send(self.agent_ports[agent_id],task)
                state = response["task"]["status"]["state"]
                if state != "TASK_STATE_REJECTED":
                    task["status"] = "assigned"
                    task["assigned_agent"] = agent_id
                    task["assigned_tick"] = self.tick
                    self.agents[agent_id]["current_task"] = task_id
                    dispatched.append({"task_id":task_id,"agent_id":agent_id})
                    self.log.write(event="task_dispatch_accepted",tick=self.tick,task_id=task_id,
                                   agent_id=agent_id,version=task["version"],protocol="A2A-1.0",state=state)
                else:
                    self.log.write(event="task_dispatch_rejected",tick=self.tick,task_id=task_id,
                                   agent_id=agent_id,reason="A2A_TASK_STATE_REJECTED")
            except Exception as exc:
                self.log.write(event="task_dispatch_failed",tick=self.tick,task_id=task_id,
                               agent_id=agent_id,error=str(exc))
        self.last_decision = {"tick":self.tick,"reason":reason,"simulation_id":simulation_id,
            "model_version":model_version,"candidate_count":len(candidates),"selected":selected,
            "alternatives":evaluations[1:],"dispatched":dispatched}
        self.decision_log.write(event="joint_plan_selected",**self.last_decision)
        self.last_plan_tick = self.tick
        self.needs_plan = False

    def run(self):
        server = start_http_server(self.port,self)
        threading.Thread(target=server.serve_forever,daemon=True).start()
        self.mcp.call("server/discover")
        self.mcp.call("tools/list")
        while True:
            try:
                tick = self.env.request("GET",self.env_port,"/snapshot")["tick"]
                self.partition = self.env.request("GET",self.env_port,"/partition")["blocked"]
                if tick != self.tick:
                    self.tick = tick
                    if self.goal and (self.needs_plan or self.tick-self.last_plan_tick >= 8):
                        self.plan()
                    self.processed_tick = self.tick
                else:
                    time.sleep(.004)
            except Exception as exc:
                self.log.write(event="loop_error",tick=self.tick,error=str(exc))
                time.sleep(.02)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port",type=int,required=True)
    parser.add_argument("--env-port",type=int,required=True)
    parser.add_argument("--mcp-port",type=int,required=True)
    parser.add_argument("--planner-port",type=int,required=True)
    parser.add_argument("--scenario",required=True)
    parser.add_argument("--method",choices=["world_model","reactive"],required=True)
    parser.add_argument("--log-dir",required=True)
    args = parser.parse_args()
    app = GeneralOrchestrator(args.port,args.env_port,args.mcp_port,args.planner_port,
                              args.scenario,args.method,args.log_dir)
    app.run()
