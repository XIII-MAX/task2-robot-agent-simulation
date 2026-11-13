import math

from closed_loop_v3.orchestrator import GeneralOrchestrator
from closed_loop_v4.scenarios import load_scenario


class DiverseOrchestrator(GeneralOrchestrator):
    def __init__(self,port,env_port,mcp_port,planner_port,scenario_name,method,log_dir):
        super().__init__(port,env_port,mcp_port,planner_port,"city_rescue",method,log_dir)
        self.scenario = load_scenario(scenario_name)

    def create_initial_tasks(self):
        if (self.planner["initial_action"] != self.scenario["initial_action"] or
                self.planner["chain"] != self.scenario["chain"]):
            raise ValueError("planner task graph does not match scenario constraints")
        if self.scenario.get("grid_search"):
            return super().create_initial_tasks()
        for template in self.scenario["initial_tasks"]:
            task = dict(template)
            task.update({"depends_on":list(template.get("depends_on",[])),"status":"pending","version":1,
                         "assigned_agent":None,"assigned_agents":[],"created_tick":0,
                         "priority":4 if task["id"] == "RELAY" else 1,
                         "team_size":template.get("team_size",1)})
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
                target = self.scenario.get("target_overrides",{}).get(action,[obj["x"],obj["y"]])
                task = {"id":f"{action}-{obj['id']}","action":action,"target":target,"object_id":obj["id"],
                    "depends_on":[],"status":"pending","version":1,"assigned_agent":None,"assigned_agents":[],
                    "created_tick":self.tick,"priority":3,"team_size":self.scenario.get("team_sizes",{}).get(action,1)}
                self.register_task(task)
                self.log.write(event="object_reported_and_task_created",tick=payload["tick"],
                               orchestrator_tick=self.tick,object_id=obj["id"],source_agent=agent_id,task_id=task["id"])

    def receive_evidence(self,evidence):
        if evidence["evidence_id"] in self.evidence:
            return {"accepted":True,"duplicate":True}
        task = self.tasks.get(evidence["task_id"])
        if not task:
            return {"accepted":False,"reason":"unknown_task"}
        self.evidence.add(evidence["evidence_id"])
        task.setdefault("team_evidence",[]).append(evidence)
        self.log.write(event="completion_evidence_accepted",**evidence)
        if task["status"] == "completed":
            return {"accepted":True,"team_evidence":len(task["team_evidence"])}
        task["status"] = "completed"
        task["completed_tick"] = evidence["completed_tick"]
        task["completion_agent"] = evidence["agent_id"]
        if evidence.get("object_id") and evidence["action"] in self.planner["chain"]:
            index = self.planner["chain"].index(evidence["action"])
            if index+1 < len(self.planner["chain"]):
                action = self.planner["chain"][index+1]
                object_id = evidence["object_id"]
                task_id = f"{action}-{object_id}"
                dependencies = [task["id"]]+self.scenario.get("extra_dependencies",{}).get(action,[])
                target = self.scenario.get("target_overrides",{}).get(action,list(task["target"]))
                next_task = {"id":task_id,"action":action,"target":target,"object_id":object_id,
                    "depends_on":dependencies,"status":"pending","version":1,"assigned_agent":None,"assigned_agents":[],
                    "created_tick":self.tick,"priority":4,"team_size":self.scenario.get("team_sizes",{}).get(action,1)}
                self.register_task(next_task)
                self.log.write(event="dependency_satisfied_next_task_created",tick=self.tick,
                               object_id=object_id,depends_on=dependencies,task_id=task_id)
        self.needs_plan = True
        return {"accepted":True}

    def release_task(self,task,reason):
        members = list(task.get("assigned_agents") or [task.get("assigned_agent")])
        self.mcp.tool("scene_release_task",{"task_id":task["id"],"reason":reason})
        for agent_id in members:
            if agent_id in self.agent_ports:
                try:
                    self.a2a.cancel(self.agent_ports[agent_id],task["id"])
                except Exception:
                    pass
        task["status"] = "pending"
        task["assigned_agent"] = None
        task["assigned_agents"] = []
        task["version"] += 1
        self.takeover_count += 1
        self.log.write(event="task_released_for_takeover",tick=self.tick,task_id=task["id"],
                       previous_agents=members,reason=reason,version=task["version"])

    def candidates(self,tasks,agents):
        strategies = self.planner["candidate_strategies"]
        results = []
        seen = set()
        for variant in range(max(1,len(strategies)*2)):
            strategy = strategies[variant%len(strategies)]
            assignments = {}
            available = {a["id"]:a for a in agents}
            for task in sorted(tasks,key=lambda t:(-t["priority"],t["id"]),reverse=bool(variant%2)):
                feasible = [a for a in available.values() if task["action"] in a["capabilities"]]
                team_size = task.get("team_size",1)
                if len(feasible) < team_size:
                    continue
                def cost(agent):
                    distance = math.hypot(agent["x"]-task["target"][0],agent["y"]-task["target"][1])
                    bias = 0
                    if strategy == "type_fit" and agent["kind"] == "aerial":
                        bias = -50 if task["action"] in ("search","survey","inventory","relay","inspect") else 50
                    elif strategy == "energy":
                        bias = -agent.get("energy",0)*.6
                    elif strategy == "balanced":
                        bias = ((variant+1)*31+sum(map(ord,agent["id"]+task["id"]))%37)
                    return distance+bias
                members = sorted(feasible,key=lambda a:(cost(a),a["id"]))[:team_size]
                assignments[task["id"]] = [a["id"] for a in members]
                for agent in members:
                    del available[agent["id"]]
            key = tuple((t,tuple(v)) for t,v in sorted(assignments.items()))
            if assignments and key not in seen:
                seen.add(key)
                results.append({"id":f"C{len(results)+1}","strategy":strategy,"assignments":assignments})
        return results

    def plan(self):
        pending = [t for t in self.tasks.values() if t["status"] == "pending" and
                   all(self.tasks.get(dep,{}).get("status") == "completed" for dep in t.get("depends_on",[]))]
        idle = self.idle_agents()
        if not pending or not idle:
            return
        candidates = self.candidates(pending,idle)
        if not candidates:
            return
        if self.method == "world_model":
            result = self.mcp.tool("forecast_simulate",{"tick":self.tick,"tasks":pending,"candidates":candidates})
            evaluations = result["evaluations"]
            simulation_id,model_version = result["simulation_id"],result["model_version"]
            reason = "MCP_assumed_forecast_counterfactual"
        else:
            evaluations = []
            task_map = {t["id"]:t for t in pending}
            for candidate in candidates:
                score = sum(math.hypot(self.agents[a]["x"]-task_map[t]["target"][0],
                                       self.agents[a]["y"]-task_map[t]["target"][1])
                            for t,members in candidate["assignments"].items() for a in members)
                evaluations.append({"candidate_id":candidate["id"],"score":score,
                                    "assignments":candidate["assignments"],"current_distance":score})
            evaluations.sort(key=lambda e:e["score"])
            simulation_id = model_version = None
            reason = "current_state_distance_only"
        selected = evaluations[0]
        task_map = {t["id"]:t for t in pending}
        dispatched = []
        self.decision_count += 1
        for task_id,members in selected["assignments"].items():
            task = task_map[task_id]
            accepted = []
            for agent_id in members:
                if task["action"] not in self.agents[agent_id]["capabilities"]:
                    continue
                try:
                    response = self.a2a.send(self.agent_ports[agent_id],task)
                    if response["task"]["status"]["state"] != "TASK_STATE_REJECTED":
                        accepted.append(agent_id)
                        self.agents[agent_id]["current_task"] = task_id
                        self.log.write(event="task_dispatch_accepted",tick=self.tick,task_id=task_id,
                                       agent_id=agent_id,version=task["version"],protocol="A2A-1.0",
                                       team_size=task.get("team_size",1))
                except Exception as exc:
                    self.log.write(event="task_dispatch_failed",tick=self.tick,task_id=task_id,
                                   agent_id=agent_id,error=str(exc))
            if len(accepted) == task.get("team_size",1):
                task["status"] = "assigned"
                task["assigned_agent"] = accepted[0]
                task["assigned_agents"] = accepted
                task["assigned_tick"] = self.tick
                dispatched.append({"task_id":task_id,"agent_ids":accepted})
            else:
                for agent_id in accepted:
                    self.a2a.cancel(self.agent_ports[agent_id],task_id)
                    self.agents[agent_id]["current_task"] = None
        self.last_decision = {"tick":self.tick,"reason":reason,"simulation_id":simulation_id,
            "model_version":model_version,"candidate_count":len(candidates),"selected":selected,
            "alternatives":evaluations[1:],"dispatched":dispatched}
        self.decision_log.write(event="joint_plan_selected",**self.last_decision)
        self.last_plan_tick = self.tick
        self.needs_plan = False

    def run(self):
        import threading
        import time
        from closed_loop_v2.common import start_http_server
        server = start_http_server(self.port,self)
        threading.Thread(target=server.serve_forever,daemon=True).start()
        while True:
            try:
                self.mcp.call("server/discover")
                self.mcp.call("tools/list")
                break
            except Exception:
                time.sleep(.05)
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
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--port",type=int,required=True)
    parser.add_argument("--env-port",type=int,required=True)
    parser.add_argument("--mcp-port",type=int,required=True)
    parser.add_argument("--planner-port",type=int,required=True)
    parser.add_argument("--scenario",required=True)
    parser.add_argument("--method",choices=["world_model","reactive"],required=True)
    parser.add_argument("--log-dir",required=True)
    args = parser.parse_args()
    app = DiverseOrchestrator(args.port,args.env_port,args.mcp_port,args.planner_port,
                              args.scenario,args.method,args.log_dir)
    app.run()
