import argparse
import itertools
import json
import math
import threading
import time
import urllib.request
import uuid

from closed_loop_v2.common import JsonlLog, start_http_server
from closed_loop_v3.a2a import agent_card, message, task_record
from closed_loop_v3.mcp_adapter import MCPClient
from closed_loop_v5.llm import XingchenAgentModel
from closed_loop_v5.navigation import local_path
from closed_loop_v5.policy import DEFAULT_POLICY
from closed_loop_v5.scenarios import load_scenario
from closed_loop_v5.world_model import LayerWorldModel


class DistributedDeviceAgent:
    def __init__(self,agent_id,port,env_port,mcp_port,scenario_name,log_dir,policy=None):
        self.agent_id,self.port = agent_id,port
        self.scenario = load_scenario(scenario_name)
        self.log = JsonlLog(f"{log_dir}/{agent_id}.jsonl")
        self.transport_log = JsonlLog(f"{log_dir}/{agent_id}_transport.jsonl")
        self.model_log = JsonlLog(f"{log_dir}/{agent_id}_world_models.jsonl")
        self.lock = threading.RLock()
        self.tick = self.processed_tick = 0
        self.agent = {"id":agent_id,"kind":"ground" if agent_id.startswith("G") else "aerial",
                      "active":True,"capabilities":self.scenario["ground_actions" if agent_id.startswith("G") else "aerial_actions"]}
        self.neighbors,self.peer_ports = {},{}
        self.team_candidates,self.team_claims,self.region_candidates,self.global_candidates = {},{},{},{}
        self.team_leader = self.region_leader = self.global_leader = None
        self.team_members,self.region_teams,self.region_summaries = {},{},{}
        self.communication_radius = self.scenario["communication_radius"][self.agent["kind"]]
        self.policy = policy or DEFAULT_POLICY
        self.models = {layer:LayerWorldModel(agent_id,layer,self.scenario,self.model_log,self.policy[layer])
                       for layer in ("device","team","region","global")}
        self.llm = XingchenAgentModel(agent_id,self.log)
        self.mcp = MCPClient(agent_id,mcp_port,f"{log_dir}/mcp_calls_{agent_id}.jsonl")
        self.ids = itertools.count(1)
        self.seen_messages,self.a2a_tasks,self.completed_tasks = set(), {},set()
        self.current_task,self.pending_tasks,self.task_records = None,{}, {}
        self.known_objects,self.known_obstacles = {},{}
        self.mission = None
        self.navigation_key,self.navigation_path = None,[]
        self.offer_cooldown,self.offer_responses,self.pending_offer_members = {},{},{}
        self.global_known_objects,self.global_evidence = {},set()
        self.leader_positions = {}
        self.evidence_outbox,self.object_outbox = {},{}
        self.region_task_ids,self.region_allocations,self.region_task_records = set(),{}, {}
        self.region_pending_allocations = {}
        self.offer_response_outbox,self.commit_outbox,self.last_offer_response = {},{},None

    @property
    def role_level(self):
        if self.global_leader == self.agent_id: return 3
        if self.region_leader == self.agent_id: return 2
        if self.team_leader == self.agent_id: return 1
        return 0

    def handle(self,method,path,payload):
        if path == "/rpc" and method == "POST":
            return 200,self.rpc(payload)
        with self.lock:
            if path == "/health":
                return 200,{"ok":True,"agent_id":self.agent_id,"tick":self.tick,"processed_tick":self.processed_tick,
                            "role_level":self.role_level,"active":self.agent.get("active",False)}
            if path == "/.well-known/agent-card.json":
                return 200,agent_card(self.agent_id,self.port,self.agent["capabilities"])
            if path == "/register" and method == "POST":
                self.peer_ports = payload["peer_ports"]
                return 200,{"ok":True}
            if path == "/mission" and method == "POST":
                if self.global_leader != self.agent_id:
                    return 409,{"accepted":False,"reason":"not_emergent_global_leader","global_leader":self.global_leader}
                self.start_mission(payload.get("text",self.scenario["goal"]))
                return 200,{"accepted":True,"global_leader":self.agent_id,"mission":self.mission}
            if path == "/state":
                return 200,self.state()
            return 404,{"error":"not_found"}

    def state(self):
        return {"agent_id":self.agent_id,"tick":self.tick,"agent":self.agent,"role_level":self.role_level,
            "team_leader":self.team_leader,"region_leader":self.region_leader,"global_leader":self.global_leader,
            "team_members":sorted(self.team_members),"region_teams":sorted(self.region_teams),
            "neighbors":sorted(self.neighbors),"current_task":self.current_task,"pending_tasks":list(self.pending_tasks.values()),
            "task_records":list(self.task_records.values()),"mission":self.mission,
            "known_objects":list(self.known_objects.values()),"llm_calls":self.llm.calls,"llm_successes":self.llm.successes,
            "model_scopes":{layer:{"simulations":m.simulations,"model_version":m.model_version,"state_version":m.state_version,
                "model_id":m.model_id,"model_type":m.model_type,"speed":m.speed} for layer,m in self.models.items()}}

    def rpc(self,payload):
        request_id = payload.get("id")
        try:
            method = payload["method"]
            params = payload.get("params",{})
            if method == "SendMessage":
                msg = params["message"]
                envelope = next(p["data"] for p in msg["parts"] if "data" in p)
                result = self.receive_envelope(envelope)
                return {"jsonrpc":"2.0","id":request_id,"result":{"message":message(data=result,role="ROLE_AGENT")}}
            if method == "GetTask":
                task_id = params["id"]
                if task_id not in self.a2a_tasks: raise ValueError("TaskNotFoundError")
                return {"jsonrpc":"2.0","id":request_id,"result":{"task":self.a2a_tasks[task_id]}}
            if method == "CancelTask":
                task_id = params["id"]
                if self.current_task and self.current_task["id"] == task_id: self.current_task = None
                if task_id in self.a2a_tasks: self.a2a_tasks[task_id]["status"] = {"state":"TASK_STATE_CANCELED"}
                return {"jsonrpc":"2.0","id":request_id,"result":{"task":self.a2a_tasks.get(task_id)}}
            raise ValueError("UnsupportedOperationError")
        except Exception as exc:
            self.log.write(event="a2a_error",tick=self.tick,request_id=request_id,error=str(exc))
            return {"jsonrpc":"2.0","id":request_id,"error":{"code":-32602,"message":str(exc)}}

    def call_rpc(self,target,payload):
        request = urllib.request.Request(f"http://127.0.0.1:{self.peer_ports[target]}/rpc",
            data=json.dumps(payload,ensure_ascii=False).encode(),method="POST",
            headers={"Content-Type":"application/json","A2A-Version":"1.0"})
        with urllib.request.urlopen(request,timeout=150) as response:
            body = json.loads(response.read().decode())
        if "error" in body: raise RuntimeError(body["error"])
        return body["result"]

    def direct(self,target,kind,payload):
        if target not in self.neighbors:
            self.transport_log.write(event="communication_rejected",tick=self.tick,source=self.agent_id,
                destination=target,kind=kind,reason="not_current_neighbor")
            raise ConnectionError(f"{target} is not a current neighbor")
        neighbor = self.neighbors[target]
        distance = math.hypot(self.agent["x"]-neighbor["x"],self.agent["y"]-neighbor["y"])
        radius = min(self.communication_radius,neighbor["communication_radius"])
        if distance > radius:
            raise ConnectionError("communication radius violated")
        envelope = {"messageId":str(uuid.uuid4()),"mode":"direct","kind":kind,"source":self.agent_id,
                    "destination":target,"payload":payload,"route":[self.agent_id]}
        started = time.perf_counter()
        try:
            result = self.call_rpc(target,{"jsonrpc":"2.0","id":next(self.ids),"method":"SendMessage",
                "params":{"message":message(data=envelope)}})
            self.transport_log.write(event="a2a_physical_hop",tick=self.tick,source=self.agent_id,destination=target,
                kind=kind,message_id=envelope["messageId"],distance=distance,radius=radius,hop_count=1,
                status="success",latency_ms=round((time.perf_counter()-started)*1000,2))
            return result["message"]["parts"][0]["data"]
        except Exception as exc:
            self.transport_log.write(event="a2a_physical_hop",tick=self.tick,source=self.agent_id,destination=target,
                kind=kind,message_id=envelope["messageId"],distance=distance,radius=radius,hop_count=1,
                status="error",error=str(exc))
            raise

    def route(self,kind,payload,destination):
        envelope = {"messageId":str(uuid.uuid4()),"mode":"routed","kind":kind,"source":self.agent_id,
                    "destination":destination,"payload":payload,"route":[self.agent_id],"ttl":10}
        self.seen_messages.add(envelope["messageId"])
        self.log.write(event="routed_message_originated",tick=self.tick,kind=kind,destination=destination,
                       message_id=envelope["messageId"])
        if self.route_matches(destination):
            result = self.receive_kind(kind,payload,envelope)
            if kind == "task_offer" and destination == self.agent_id:
                task_id = payload["task"]["id"]
                self.offer_response_outbox[task_id] = {"destination":self.agent_id,"response":result}
                self.route("offer_response",{"task_id":task_id,"response":result},self.agent_id)
        self.forward(envelope)

    def route_matches(self,destination):
        return (destination in ("all",self.agent_id) or
                (destination == "team_leaders" and self.team_leader == self.agent_id) or
                (destination == "region_leaders" and self.region_leader == self.agent_id) or
                (destination == "global_leader" and self.global_leader == self.agent_id))

    def forward(self,envelope):
        for target in list(self.neighbors):
            if target in envelope["route"]: continue
            outgoing = dict(envelope)
            outgoing["route"] = envelope["route"]+[self.agent_id]
            outgoing["ttl"] = envelope["ttl"]-1
            if outgoing["ttl"] <= 0: continue
            neighbor = self.neighbors[target]
            distance = math.hypot(self.agent["x"]-neighbor["x"],self.agent["y"]-neighbor["y"])
            radius = min(self.communication_radius,neighbor["communication_radius"])
            if distance > radius: continue
            try:
                self.call_rpc(target,{"jsonrpc":"2.0","id":next(self.ids),"method":"SendMessage",
                    "params":{"message":message(data=outgoing)}})
                self.transport_log.write(event="a2a_physical_hop",tick=self.tick,source=self.agent_id,destination=target,
                    kind=envelope["kind"],message_id=envelope["messageId"],distance=distance,radius=radius,
                    hop_count=len(outgoing["route"])-1,status="forwarded")
            except Exception as exc:
                self.transport_log.write(event="a2a_physical_hop",tick=self.tick,source=self.agent_id,destination=target,
                    kind=envelope["kind"],message_id=envelope["messageId"],distance=distance,radius=radius,
                    status="error",error=str(exc))

    def receive_envelope(self,envelope):
        message_id = envelope["messageId"]
        if message_id in self.seen_messages: return {"duplicate":True}
        self.seen_messages.add(message_id)
        source = envelope["source"]
        if envelope["mode"] == "direct" and source not in self.neighbors:
            self.transport_log.write(event="neighbor_table_late",tick=self.tick,source=source,
                destination=self.agent_id,kind=envelope["kind"],reason="sender_validated_hop_before_receiver_discovery")
        if envelope["mode"] == "routed":
            matched = self.route_matches(envelope["destination"])
            result = self.receive_kind(envelope["kind"],envelope["payload"],envelope) if matched else None
            if matched and envelope["kind"] == "task_offer":
                task_id = envelope["payload"]["task"]["id"]
                self.offer_response_outbox[task_id] = {"destination":envelope["source"],"response":result}
                self.route("offer_response",{"task_id":task_id,"response":result},envelope["source"])
            self.forward(envelope)
            return {"received":True,"route":envelope["route"]+[self.agent_id]}
        result = self.receive_kind(envelope["kind"],envelope["payload"],envelope)
        return {"received":True,"result":result}

    def receive_kind(self,kind,p,envelope):
        if kind == "team_candidate":
            self.team_candidates[p["agent_id"]] = p
        elif kind == "team_claim":
            self.team_claims[p["agent_id"]] = p
        elif kind == "team_join":
            if self.team_leader == self.agent_id:
                self.team_members[p["agent"]["id"]] = p["agent"]
                self.log.write(event="team_member_joined",tick=self.tick,member=p["agent"]["id"])
        elif kind == "member_status":
            if self.team_leader == self.agent_id: self.team_members[p["agent"]["id"]] = p["agent"]
        elif kind == "global_position":
            self.leader_positions[p["agent_id"]] = p["position"]
        elif kind == "region_candidate":
            self.region_candidates[p["agent_id"]] = p
        elif kind == "region_join":
            if self.region_leader == self.agent_id:
                self.region_teams[p["team_id"]] = p["summary"]
        elif kind == "global_candidate":
            self.global_candidates[p["agent_id"]] = p
        elif kind == "global_join":
            if self.global_leader == self.agent_id: self.region_summaries[p["region_id"]] = p["summary"]
        elif kind == "mission_sync":
            self.mission = p["mission"]
            self.global_leader = p["global_leader"]
            if p.get("position"): self.leader_positions[self.global_leader] = p["position"]
            self.log.write(event="mission_synchronized",tick=self.tick,global_leader=self.global_leader)
            if self.region_leader == self.agent_id:
                self.route("global_join",{"region_id":self.agent_id,"summary":self.region_summary()},self.global_leader)
        elif kind == "region_task_reject":
            if self.global_leader == self.agent_id:
                for task_id in p["task_ids"]:
                    task = self.task_records.get(task_id)
                    if not task or task["status"] == "completed": continue
                    task["status"] = "pending"; task["region_id"] = None
                    excluded = task.setdefault("excluded_entities",[])
                    if envelope["source"] not in excluded: excluded.append(envelope["source"])
                    self.log.write(event="global_region_rejected_reallocate",tick=self.tick,task_id=task_id,rejected_region=envelope["source"])
        elif kind == "region_tasks":
            if self.region_leader == self.agent_id:
                self.mission = self.mission or p["mission"]
                fresh = []
                for task in p["tasks"]:
                    self.region_task_records[task["id"]] = dict(task)
                    if task["id"] not in self.region_task_ids:
                        self.region_task_ids.add(task["id"]); fresh.append(task)
                for task in fresh: self.region_pending_allocations[task["id"]] = task
        elif kind == "team_tasks":
            if self.team_leader == self.agent_id:
                self.mission = self.mission or p["mission"]
                for incoming in p["tasks"]:
                    if incoming["id"] in self.pending_tasks: continue
                    task = dict(incoming)
                    task["status"] = "pending"
                    self.pending_tasks[task["id"]] = task
                    self.task_records.setdefault(task["id"],dict(task))
        elif kind == "task_offer":
            return self.accept_offer(p["task"])
        elif kind == "offer_ack":
            self.offer_response_outbox.pop(p["task_id"],None)
        elif kind == "commit_ack":
            self.commit_outbox.pop((p["task_id"],envelope["source"]),None)
        elif kind == "offer_response":
            if self.team_leader == self.agent_id:
                self.route("offer_ack",{"task_id":p["task_id"]},envelope["source"])
                task_id = p["task_id"]
                if task_id not in self.pending_offer_members:
                    task = self.pending_tasks.get(task_id) or self.task_records.get(task_id)
                    committed = ((self.current_task and self.current_task["id"] == task_id and self.current_task.get("committed")) or
                                 (task and task.get("status") in ("assigned", "completed")))
                    if p["response"].get("accepted") and not committed:
                        self.route("task_cancel",{"task_id":task_id},envelope["source"])
                    else:
                        self.log.write(event="late_offer_response_ignored",tick=self.tick,task_id=task_id,
                                       committed=bool(committed),source=envelope["source"])
                else:
                    self.offer_responses[(task_id,envelope["source"])] = p["response"]
        elif kind == "task_commit":
            if self.current_task and self.current_task["id"] == p["task_id"]:
                self.current_task["committed"] = True
                self.route("commit_ack",{"task_id":p["task_id"]},envelope["source"])
        elif kind == "task_cancel":
            self.last_offer_response = None
            self.mcp.tool("scene_release_task",{"task_id":p["task_id"],"reason":"offer_not_committed"})
            if self.current_task and self.current_task["id"] == p["task_id"]: self.current_task = None
        elif kind == "object_report":
            if self.global_leader == self.agent_id:
                self.global_object_report(p)
                self.route("object_ack",{"object_id":p["object"]["id"]},envelope["source"])
        elif kind == "evidence_ack":
            self.evidence_outbox.pop(p["evidence_id"],None)
        elif kind == "object_ack":
            self.object_outbox.pop(p["object_id"],None)
        elif kind == "team_evidence":
            if self.team_leader == self.agent_id:
                self.route("evidence_ack",{"evidence_id":p["evidence_id"]},envelope["source"])
                if self.region_leader:
                    self.evidence_outbox[p["evidence_id"]] = {"kind":"region_evidence","destination":self.region_leader,"evidence":p}
                    self.route("region_evidence",p,self.region_leader)
                record = self.task_records.get(p["task_id"])
                if record and self.global_leader != self.agent_id:
                    record.update({"status":"completed","completed_tick":p["completed_tick"],"completion_agent":p["agent_id"]})
                if p["task_id"] in self.pending_tasks:
                    self.pending_tasks[p["task_id"]].update({"status":"completed","completed_tick":p["completed_tick"]})
                self.pending_offer_members.pop(p["task_id"],None)
                for key in list(self.commit_outbox):
                    if key[0] == p["task_id"]: self.commit_outbox.pop(key,None)
        elif kind == "region_evidence":
            if self.region_leader == self.agent_id and self.global_leader:
                self.route("evidence_ack",{"evidence_id":p["evidence_id"]},envelope["source"])
                self.region_allocations.pop(p["task_id"],None)
                self.evidence_outbox[p["evidence_id"]] = {"kind":"global_evidence","destination":self.global_leader,"evidence":p}
                self.route("global_evidence",p,self.global_leader)
        elif kind == "global_evidence":
            if self.global_leader == self.agent_id:
                self.route("evidence_ack",{"evidence_id":p["evidence_id"]},envelope["source"])
                self.global_receive_evidence(p)
        return {"accepted":True}

    def score(self):
        degree_weight = self.policy["team"].get("leader_degree_weight",2.0)
        capability_score = sum((i+1)*ord(c) for i,c in enumerate(self.agent_id))%19
        return self.agent.get("energy",0)+degree_weight*len(self.neighbors)+capability_score*.5

    def team_summary(self):
        return {"team_id":self.agent_id,"leader":self.agent_id,"members":list(self.team_members.values()),
                "centroid":[sum(a["x"] for a in self.team_members.values())/max(1,len(self.team_members)),
                            sum(a["y"] for a in self.team_members.values())/max(1,len(self.team_members))],
                "score":self.score()}

    def region_summary(self):
        teams = dict(self.region_teams)
        if self.team_leader == self.agent_id: teams[self.agent_id] = self.team_summary()
        members = [a for team in teams.values() for a in team["members"]]
        return {"region_id":self.agent_id,"leader":self.agent_id,"teams":teams,
                "centroid":[sum(a["x"] for a in members)/max(1,len(members)),sum(a["y"] for a in members)/max(1,len(members))],
                "score":self.score()}

    def organize(self):
        if self.tick == 2:
            payload = {"agent_id":self.agent_id,"score":self.score(),"agent":self.agent}
            self.team_candidates[self.agent_id] = payload
            for target in list(self.neighbors):
                try: self.direct(target,"team_candidate",payload)
                except Exception: pass
        if self.tick == 3 and self.team_candidates:
            best = max(self.team_candidates.values(),key=lambda p:(p["score"],p["agent_id"]))
            if best["agent_id"] == self.agent_id:
                self.team_leader = self.agent_id
                self.team_members[self.agent_id] = dict(self.agent)
                payload = {"agent_id":self.agent_id,"score":self.score(),"agent":self.agent}
                self.team_claims[self.agent_id] = payload
                self.log.write(event="emergent_team_leader",tick=self.tick,leader=self.agent_id,
                    ballot={k:v["score"] for k,v in self.team_candidates.items()},mechanism="two_phase_neighbor_local_maximum")
                for target in list(self.neighbors):
                    try: self.direct(target,"team_claim",payload)
                    except Exception: pass
        if self.tick == 4 and self.team_leader is None and not self.team_claims:
            self.team_leader = self.agent_id
            self.team_members[self.agent_id] = dict(self.agent)
            self.team_claims[self.agent_id] = {"agent_id":self.agent_id,"score":self.score(),"agent":self.agent}
            self.log.write(event="emergent_team_leader",tick=self.tick,leader=self.agent_id,mechanism="isolated_self_nomination")
        if self.tick == 4 and self.team_leader is None and self.team_claims:
            leader = max(self.team_claims.values(),key=lambda p:(p["score"],p["agent_id"]))["agent_id"]
            self.team_leader = leader
            self.direct(leader,"team_join",{"agent":self.agent})
        if self.tick == 5 and self.team_leader == self.agent_id:
            payload = {"agent_id":self.agent_id,"score":self.score(),"summary":self.team_summary()}
            self.region_candidates[self.agent_id] = payload
            self.route("region_candidate",payload,"team_leaders")
        if self.tick == 6 and self.team_leader == self.agent_id:
            direct = [p for k,p in self.region_candidates.items() if k == self.agent_id or k in self.neighbors]
            if not direct:
                direct = [{"agent_id":self.agent_id,"score":self.score(),"summary":self.team_summary()}]
                self.region_candidates[self.agent_id] = direct[0]
            leader = max(direct,key=lambda p:(p["score"],p["agent_id"]))["agent_id"]
            self.region_leader = leader
            if leader == self.agent_id:
                self.region_teams[self.agent_id] = self.team_summary()
                self.log.write(event="emergent_region_leader",tick=self.tick,leader=leader,
                    ballot={k:v["score"] for k,v in self.region_candidates.items()},mechanism="elected_team_leader_ballot")
            else: self.route("region_join",{"team_id":self.agent_id,"summary":self.team_summary()},leader)
        if self.tick == 7 and self.region_leader == self.agent_id:
            payload = {"agent_id":self.agent_id,"score":self.score(),"summary":self.region_summary()}
            self.global_candidates[self.agent_id] = payload
            self.route("global_candidate",payload,"region_leaders")
        if self.tick == 9 and self.region_leader == self.agent_id:
            if not self.global_candidates:
                self.global_candidates[self.agent_id] = {"agent_id":self.agent_id,"score":self.score(),"summary":self.region_summary()}
            leader = max(self.global_candidates.values(),key=lambda p:(p["score"],p["agent_id"]))["agent_id"]
            self.global_leader = leader
            if leader == self.agent_id:
                self.region_summaries[self.agent_id] = self.region_summary()
                self.log.write(event="emergent_global_leader",tick=self.tick,leader=leader,
                    ballot={k:v["score"] for k,v in self.global_candidates.items()},mechanism="elected_region_leader_ballot")
            else: self.route("global_join",{"region_id":self.agent_id,"summary":self.region_summary()},leader)
        if self.tick > 9 and self.global_leader is None and self.region_leader:
            candidates = list(self.global_candidates.values())
            if candidates:
                self.global_leader = max(candidates,key=lambda p:(p["score"],p["agent_id"]))["agent_id"]

    def start_mission(self,goal):
        public = {k:v for k,v in self.scenario.items() if k not in ("object_positions","starts")}
        result = self.llm.decide("global","你是涌现出的总负责人。根据目标生成合法任务链。输出initial_action、chain、candidate_strategies、rationale。chain必须是场景object_workflow的合法拓扑序，只包含对象处理动作，不得重复initial_action；可并行分支可任意排序。",
            {"goal":goal,"public_scenario":public},self.tick)
        positions = {action:index for index,action in enumerate(result["chain"])}
        order_valid = all(dep not in positions or positions[dep] < positions[item["action"]]
            for item in self.scenario["object_workflow"] for dep in item.get("depends_on",[]))
        if (result["initial_action"] != self.scenario["initial_action"] or len(result["chain"]) != len(self.scenario["object_workflow"]) or
                set(result["chain"]) != {item["action"] for item in self.scenario["object_workflow"]} or not order_valid):
            raise ValueError("global LLM task DAG rejected")
        if not set(result["candidate_strategies"]) <= set(self.scenario["allowed_strategies"]):
            raise ValueError("global LLM strategy rejected")
        self.mission = {"goal":goal,"planner_mode":"xingchen_live","model":self.llm.model,**result}
        self.task_records = {}
        for template in self.scenario["initial_tasks"]:
            task = self.new_task(template)
            self.task_records[task["id"]] = task
        self.log.write(event="global_goal_understood",tick=self.tick,goal=goal,mission=self.mission)
        self.route("mission_sync",{"mission":self.mission,"global_leader":self.agent_id,"position":[self.agent["x"],self.agent["y"]]},"all")
        self.log.write(event="global_mission_ready_async_allocation",tick=self.tick)

    def new_task(self,template):
        task = dict(template)
        task.update({"depends_on":list(template.get("depends_on",[])),"status":"pending","version":1,
            "assigned_agents":[],"created_tick":self.tick,"priority":template.get("priority",1),
            "team_size":template.get("team_size",self.scenario.get("team_sizes",{}).get(task["action"],1))})
        return task

    def assignment_candidates(self,tasks,entities,strategies,exclusive=True):
        results,seen = [],set()
        for variant in range(max(1,len(strategies)*2)):
            strategy = strategies[variant%len(strategies)]
            assignments,available = {},dict(entities)
            for task in sorted(tasks,key=lambda t:t["id"],reverse=bool(variant%2)):
                feasible = [e for e in available.values() if e["id"] not in task.get("excluded_entities",[]) and
                            ((not e.get("members") and task["action"] in e.get("capabilities",[])) or
                            (e.get("members") and sum(task["action"] in a["capabilities"] for a in e["members"]) >= task.get("team_size",1)))]
                size = task.get("team_size",1) if exclusive else 1
                if len(feasible) < size: continue
                def cost(entity):
                    distance = math.hypot(entity["x"]-task["target"][0],entity["y"]-task["target"][1])
                    if strategy == "energy": distance -= entity.get("energy",0)*.6
                    if strategy == "type_fit":
                        preferred = self.scenario["action_specs"][task["action"]].get("preferred_kind")
                        distance -= 60 if preferred and entity["kind"] == preferred else 0
                    if strategy == "balanced": distance += (sum(map(ord,entity["id"]+task["id"]))%43)
                    return distance
                chosen = sorted(feasible,key=lambda e:(cost(e),e["id"]))[:size]
                assignments[task["id"]] = [e["id"] for e in chosen]
                if exclusive:
                    for entity in chosen: available.pop(entity["id"],None)
            key = tuple((k,tuple(v)) for k,v in sorted(assignments.items()))
            if assignments and key not in seen:
                seen.add(key); results.append({"id":f"C{len(results)+1}","strategy":strategy,"assignments":assignments})
        return results

    def choose_candidate(self,layer,evaluations):
        compact = [{"candidate_id":e["candidate_id"],"score":round(e["score"],3),"makespan":round(e["makespan"],3),
                    "risk":round(e["risk"],3),"assignments":e["assignments"]} for e in evaluations]
        result = self.llm.decide(layer,"你是该层经选举产生的负责人。世界模型已完成反事实预演。只能从给定候选中选择，输出selected_candidate_id和中文rationale。不得创建候选或修改分配。",
            {"candidates":compact},self.tick)
        selected = next(e for e in evaluations if e["candidate_id"] == result["selected_candidate_id"])
        self.log.write(event="layer_plan_selected",tick=self.tick,layer=layer,selected=selected["candidate_id"],
                       rationale=result.get("rationale"),candidate_count=len(evaluations))
        return selected

    def allocate_global(self):
        if not self.mission or not self.region_summaries: return
        pending = [t for t in self.task_records.values() if t["status"] == "pending" and
                   all(self.task_records.get(d,{}).get("status") == "completed" for d in t["depends_on"])]
        if not pending: return
        entities = {}
        for region_id,summary in self.region_summaries.items():
            members = [a for team in summary["teams"].values() for a in team["members"]]
            if members: entities[region_id] = {"id":region_id,"kind":"aerial","x":summary["centroid"][0],"y":summary["centroid"][1],
                "energy":sum(a["energy"] for a in members)/len(members),"members":members,"capabilities":[]}
        tasks = list(pending)
        candidates = self.assignment_candidates(tasks,entities,self.mission["candidate_strategies"],exclusive=False)
        if not candidates: return
        evaluations = self.models["global"].simulate(self.tick,candidates,entities,tasks)
        try: selected = self.choose_candidate("global",evaluations)
        except Exception as exc:
            self.log.write(event="global_allocation_retry_pending",tick=self.tick,tasks=[t["id"] for t in tasks],error=str(exc))
            return
        for task_id,region_ids in selected["assignments"].items():
            task = self.task_records[task_id]
            if task["status"] != "pending":
                self.log.write(event="stale_global_allocation_discarded",tick=self.tick,task_id=task_id,status=task["status"])
                continue
            task["status"] = "region_assigned"; task["region_id"] = region_ids[0]
            self.route("region_tasks",{"tasks":[task],"mission":self.mission},region_ids[0])

    def allocate_region(self,tasks):
        if not self.mission:
            leader = self.global_leader
            self.log.write(event="region_waiting_for_mission",tick=self.tick,global_leader=leader)
            return
        teams = dict(self.region_teams)
        if self.team_leader == self.agent_id: teams[self.agent_id] = self.team_summary()
        entities = {}
        for team_id,summary in teams.items():
            members = summary["members"]
            entities[team_id] = {"id":team_id,"kind":members[0]["kind"],"x":summary["centroid"][0],"y":summary["centroid"][1],
                "energy":sum(a["energy"] for a in members)/len(members),"members":members,"capabilities":[]}
        candidates = self.assignment_candidates(tasks,entities,self.mission["candidate_strategies"],exclusive=False)
        if not candidates:
            self.log.write(event="region_no_capable_team",tick=self.tick,tasks=[t["id"] for t in tasks])
            for task in tasks: self.region_task_ids.discard(task["id"])
            if self.global_leader:
                self.route("region_task_reject",{"task_ids":[t["id"] for t in tasks]},self.global_leader)
            return
        evaluations = self.models["region"].simulate(self.tick,candidates,entities,tasks)
        selected = self.choose_candidate("region",evaluations)
        for task_id,team_ids in selected["assignments"].items():
            allocated = self.region_task_records.get(task_id,next(t for t in tasks if t["id"]==task_id))
            self.region_allocations[task_id] = {"task":allocated,"team_id":team_ids[0]}
            self.route("team_tasks",{"tasks":[allocated],"mission":self.mission},team_ids[0])

    def create_ready_object_tasks(self,obj,source_agent=None):
        initial_ids = {task["id"] for task in self.scenario["initial_tasks"]}
        for template in self.scenario["object_workflow"]:
            object_id = obj["id"]
            task_id = "{}-{}".format(template["id"],object_id)
            if task_id in self.task_records: continue
            dependencies = [dep if dep in initial_ids else "{}-{}".format(dep,object_id)
                            for dep in template.get("depends_on",[])]
            if not all(self.task_records.get(dep,{}).get("status") == "completed" for dep in dependencies): continue
            target = template.get("target",self.scenario.get("target_overrides",{}).get(template["action"],[obj["x"],obj["y"]]))
            task = self.new_task({"id":task_id,"action":template["action"],"target":target,"object_id":object_id,
                "depends_on":dependencies,"priority":template.get("priority",3),"team_size":template.get("team_size",
                self.scenario.get("team_sizes",{}).get(template["action"],1))})
            self.task_records[task_id] = task
            self.log.write(event="global_object_task_created" if source_agent else "global_next_task_created",
                tick=self.tick,object_id=object_id,source_agent=source_agent,task_id=task_id,depends_on=dependencies)

    def global_object_report(self,p):
        obj = p["object"]
        if obj["id"] in self.global_known_objects: return
        self.global_known_objects[obj["id"]] = obj
        self.create_ready_object_tasks(obj,p["source_agent"])

    def global_receive_evidence(self,e):
        if e["evidence_id"] in self.global_evidence: return
        self.global_evidence.add(e["evidence_id"])
        task = self.task_records.get(e["task_id"])
        if not task or task["status"] == "completed": return
        task.update({"status":"completed","completed_tick":e["completed_tick"],"completion_agent":e["agent_id"]})
        self.log.write(event="global_completion_evidence",tick=self.tick,**e)
        if e.get("object_id"):
            obj = self.global_known_objects.get(e["object_id"])
            if obj: self.create_ready_object_tasks(obj)

    def process_region_allocations(self):
        if self.region_leader != self.agent_id or not self.region_pending_allocations: return
        tasks = list(self.region_pending_allocations.values())
        try: self.allocate_region(tasks)
        except Exception as exc:
            self.log.write(event="region_allocation_retry_pending",tick=self.tick,tasks=[t["id"] for t in tasks],error=str(exc))
            return
        for task in tasks: self.region_pending_allocations.pop(task["id"],None)

    def resolve_offers(self):
        for task_id,members in list(self.pending_offer_members.items()):
            responses = {m:self.offer_responses.get((task_id,m)) for m in members}
            complete = all(responses.values())
            timed_out = time.time()-self.pending_tasks[task_id].get("offered_wall_time",time.time()) > 120
            if self.tick % 6 == 0:
                for member,response in responses.items():
                    if response is None: self.route("task_offer",{"task":self.pending_tasks[task_id]},member)
            if not complete and not timed_out: continue
            accepted = [m for m,r in responses.items() if r and r.get("accepted")]
            task = self.pending_tasks[task_id]
            if complete and len(accepted) == task.get("team_size",1):
                task.update({"status":"assigned","assigned_agents":members,"assigned_tick":self.tick})
                for member in members:
                    self.commit_outbox[(task_id,member)] = task
                    self.route("task_commit",{"task_id":task_id},member)
                self.log.write(event="team_task_dispatched",tick=self.tick,task_id=task_id,members=members,
                               protocol="reliable_multihop_offer_commit")
            else:
                for member in members:
                    self.route("task_cancel",{"task_id":task_id},member)
                    if member in self.team_members: self.team_members[member]["current_task"] = None
                task["status"] = "pending"
                self.offer_cooldown[task_id] = self.tick+3
                self.log.write(event="team_offer_not_committed",tick=self.tick,task_id=task_id,
                               responses={m:r or {"timeout":True} for m,r in responses.items()})
            self.pending_offer_members.pop(task_id,None)
            for member in members: self.offer_responses.pop((task_id,member),None)

    def allocate_team(self):
        self.resolve_offers()
        if self.team_leader != self.agent_id or not self.pending_tasks or not self.team_members: return
        idle = {k:a for k,a in self.team_members.items() if a.get("active") and not a.get("current_task")}
        tasks = [t for t in self.pending_tasks.values() if t["status"] == "pending" and self.tick >= self.offer_cooldown.get(t["id"],0)]
        if not idle or not tasks: return
        candidates = self.assignment_candidates(tasks,idle,self.mission["candidate_strategies"])
        if not candidates: return
        evaluations = self.models["team"].simulate(self.tick,candidates,idle,tasks)
        try: selected = self.choose_candidate("team",evaluations)
        except Exception as exc:
            self.log.write(event="team_allocation_retry_pending",tick=self.tick,tasks=[t["id"] for t in tasks],error=str(exc))
            for task in tasks: self.offer_cooldown[task["id"]] = self.tick+5
            return
        for task_id,member_ids in selected["assignments"].items():
            task = self.pending_tasks[task_id]
            task["status"] = "offering"
            task["offered_tick"] = self.tick
            task["offered_wall_time"] = time.time()
            self.pending_offer_members[task_id] = list(member_ids)
            for member_id in member_ids:
                self.team_members[member_id]["current_task"] = task_id
                self.route("task_offer",{"task":task},member_id)

    def accept_offer(self,task):
        if self.current_task and self.current_task["id"] == task["id"] and self.last_offer_response:
            return self.last_offer_response
        self.a2a_tasks.setdefault(task["id"],task_record(task["id"],"TASK_STATE_SUBMITTED"))
        if (not self.agent.get("active") or self.current_task or task["action"] not in self.agent["capabilities"] or
                task["id"] in self.completed_tasks):
            return {"accepted":False,"reason":"local_hard_constraint"}
        agents = {self.agent_id:self.agent}
        candidate = {"id":"LOCAL","assignments":{task["id"]:[self.agent_id]}}
        evaluation = self.models["device"].simulate(self.tick,[candidate],agents,[task])[0]
        estimate = evaluation["details"][0]["members"][0]
        result = self.llm.decide("device","你是物理设备上的局部Agent。根据局部世界模型预演决定是否接受任务。硬约束已满足时，若success_probability不低于阈值应接受。输出accept布尔值和中文rationale。",
            {"task":task,"local_estimate":estimate,"acceptance_threshold":self.policy["device"]["acceptance_threshold"]},self.tick)
        accepted = result["accept"] is True and estimate["success_probability"] >= self.policy["device"]["acceptance_threshold"]
        if accepted:
            self.current_task = dict(task)
            self.current_task["committed"] = False
            self.current_task.setdefault("waypoint_index",0)
            self.a2a_tasks[task["id"]]["status"] = {"state":"TASK_STATE_WORKING"}
            self.log.write(event="local_task_accepted",tick=self.tick,task_id=task["id"],forecast=estimate,rationale=result.get("rationale"))
        self.last_offer_response = {"accepted":accepted,"reason":result.get("rationale"),"forecast":estimate}
        return self.last_offer_response

    def target(self):
        task = self.current_task
        return task["waypoints"][task["waypoint_index"]] if task.get("waypoints") else task["target"]

    def navigation_target(self,target):
        task = self.current_task
        key = task["id"],task.get("waypoint_index",0),len(self.known_obstacles)
        if key != self.navigation_key or not self.navigation_path:
            self.navigation_key = key
            self.navigation_path = local_path(self.agent,target,list(self.known_obstacles.values()),self.scenario["area"])
        while self.navigation_path and math.hypot(self.agent["x"]-self.navigation_path[0][0],self.agent["y"]-self.navigation_path[0][1]) < 13:
            self.navigation_path.pop(0)
        return self.navigation_path[0] if self.navigation_path else target

    def execute_current(self):
        task = self.current_task
        target = self.target()
        if math.hypot(self.agent["x"]-target[0],self.agent["y"]-target[1]) > 16:
            result = self.mcp.tool("scene_move",{"agent_id":self.agent_id,"target":self.navigation_target(target)})
            self.agent = result["agent"]
            return
        task["target"] = list(target)
        self.mcp.tool("scene_register_task",{"task":task})
        result = self.mcp.tool("scene_execute",{"agent_id":self.agent_id,"task_id":task["id"]})
        if not result.get("ok"):
            self.log.write(event="execution_rejected",tick=self.tick,task_id=task["id"],reason=result.get("reason"))
            return
        if not result.get("complete"): return
        if task.get("waypoints") and task["waypoint_index"]+1 < len(task["waypoints"]):
            task["waypoint_index"] += 1
            self.mcp.tool("scene_register_task",{"task":task})
            return
        evidence = {"evidence_id":"E-{}-{}".format(task["id"],self.agent_id),"task_id":task["id"],"agent_id":self.agent_id,
                    "action":task["action"],"object_id":task.get("object_id"),"completed_tick":self.tick,"version":task["version"]}
        self.completed_tasks.add(task["id"])
        self.offer_response_outbox.pop(task["id"],None)
        self.current_task = None
        artifact = {"artifactId":"artifact-{}-{}".format(task["id"],self.agent_id),"name":"环境完成证据",
                    "parts":[{"data":evidence,"mediaType":"application/json"}]}
        self.a2a_tasks[task["id"]]["status"] = {"state":"TASK_STATE_COMPLETED"}
        self.a2a_tasks[task["id"]]["artifacts"] = [artifact]
        self.log.write(event="environment_completion_evidence",tick=self.tick,**evidence)
        if self.team_leader:
            self.evidence_outbox[evidence["evidence_id"]] = {"kind":"team_evidence","destination":self.team_leader,"evidence":evidence}
            self.route("team_evidence",evidence,self.team_leader)

    def report_objects(self):
        if not self.mission or not self.team_leader: return
        for obj in self.known_objects.values():
            key = "reported:{}".format(obj["id"])
            if key in self.completed_tasks: continue
            self.completed_tasks.add(key)
            self.object_outbox[obj["id"]] = obj
            self.route("object_report",{"object":obj,"source_agent":self.agent_id},"global_leader")

    def flush_reliable_messages(self):
        if self.tick % 6 == 0:
            for item in list(self.evidence_outbox.values()):
                kind = item["kind"]
                destination = self.team_leader if kind == "team_evidence" else self.region_leader if kind == "region_evidence" else self.global_leader
                if destination: self.route(kind,item["evidence"],destination)
                evidence = item["evidence"]
                if kind == "team_evidence" and self.tick-evidence["completed_tick"] > 30 and self.global_leader:
                    self.route("global_evidence",evidence,"global_leader")
                    self.log.write(event="evidence_escalated_to_global",tick=self.tick,evidence_id=evidence["evidence_id"],age=self.tick-evidence["completed_tick"])
            for task_id,item in list(self.offer_response_outbox.items()):
                self.route("offer_response",{"task_id":task_id,"response":item["response"]},item["destination"])
            for (task_id,member),task in list(self.commit_outbox.items()):
                self.route("task_commit",{"task_id":task_id},member)
            for obj in list(self.object_outbox.values()):
                self.route("object_report",{"object":obj,"source_agent":self.agent_id},"global_leader")
            for allocation in list(self.region_allocations.values()):
                self.route("team_tasks",{"tasks":[allocation["task"]],"mission":self.mission},allocation["team_id"])
        if self.tick % 10 == 0:
            if self.team_leader == self.agent_id and self.region_leader:
                self.route("region_join",{"team_id":self.agent_id,"summary":self.team_summary()},self.region_leader)
            if self.region_leader == self.agent_id and self.global_leader:
                self.route("global_join",{"region_id":self.agent_id,"summary":self.region_summary()},self.global_leader)
            if self.global_leader == self.agent_id:
                self.route("global_position",{"agent_id":self.agent_id,"position":[self.agent["x"],self.agent["y"]]},"all")
                self.allocate_global()
                for task in list(self.task_records.values()):
                    if task["status"] == "region_assigned" and task.get("region_id"):
                        self.route("region_tasks",{"tasks":[task],"mission":self.mission},task["region_id"])

    def recover_communication(self):
        if self.tick % 12 != 0 or (self.current_task and self.current_task.get("committed")): return
        global_pending = self.global_leader == self.agent_id and any(
            task["status"] != "completed" for task in self.task_records.values())
        if not (self.evidence_outbox or self.object_outbox or self.offer_response_outbox or global_pending): return
        starts = self.scenario["starts"]
        target = [sum(p[0] for p in starts)/len(starts),sum(p[1] for p in starts)/len(starts)]
        if math.hypot(self.agent["x"]-target[0],self.agent["y"]-target[1]) < 80: return
        path = local_path(self.agent,target,list(self.known_obstacles.values()),self.scenario["area"])
        waypoint = path[0] if path else target
        result = self.mcp.tool("scene_move",{"agent_id":self.agent_id,"target":waypoint})
        self.agent = result["agent"]
        self.log.write(event="communication_recovery_move",tick=self.tick,target_leader="deployment_rendezvous",target=target,
                       pending_evidence=len(self.evidence_outbox),pending_objects=len(self.object_outbox),
                       pending_offer_responses=len(self.offer_response_outbox),global_pending=global_pending)

    def run(self):
        server = start_http_server(self.port,self)
        threading.Thread(target=server.serve_forever,daemon=True).start()
        while True:
            try:
                self.mcp.call("server/discover"); self.mcp.call("tools/list"); break
            except Exception: time.sleep(.05)
        while True:
            try:
                sense = self.mcp.tool("scene_sense",{"agent_id":self.agent_id})
                tick = sense["tick"]
                if tick == self.tick: time.sleep(.004); continue
                self.tick = tick
                self.agent = sense["agent"]
                self.communication_radius = sense["communication_radius"]
                self.neighbors = {a["id"]:{**a,"communication_radius":self.scenario["communication_radius"][a["kind"]]}
                                  for a in sense["nearby_agents"]}
                for obj in sense["objects"]: self.known_objects[obj["id"]] = obj
                for obstacle in sense["obstacles"]: self.known_obstacles[obstacle["id"]] = obstacle
                for model in self.models.values(): model.observe(self.agent,list(self.known_objects.values()),list(self.known_obstacles.values()))
                self.models["device"].calibrate(self.agent["kind"],self.agent.get("last_distance",0),self.tick)
                self.organize()
                if self.tick > 9 and self.global_leader and self.mission is None and self.global_leader != self.agent_id:
                    pass
                self.report_objects()
                self.flush_reliable_messages()
                self.recover_communication()
                if self.tick % 3 == 0 and self.team_leader and self.team_leader != self.agent_id:
                    self.route("member_status",{"agent":{**self.agent,"current_task":self.current_task["id"] if self.current_task else None}},self.team_leader)
                self.process_region_allocations()
                if self.role_level >= 1:
                    if self.team_leader == self.agent_id: self.team_members[self.agent_id] = {**self.agent,"current_task":self.current_task["id"] if self.current_task else None}
                    if self.mission: self.allocate_team()
                    else: self.resolve_offers()
                if self.agent["active"] and self.current_task and self.current_task.get("committed"): self.execute_current()
                self.processed_tick = self.tick
            except Exception as exc:
                import traceback
                self.log.write(event="loop_error",tick=self.tick,error=str(exc),traceback=traceback.format_exc())
                self.processed_tick = self.tick
                time.sleep(.05)


if __name__ == "__main__":
    from closed_loop_v2.common import read_json
    parser = argparse.ArgumentParser()
    parser.add_argument("--agent-id",required=True); parser.add_argument("--port",type=int,required=True)
    parser.add_argument("--env-port",type=int,required=True); parser.add_argument("--mcp-port",type=int,required=True)
    parser.add_argument("--scenario",required=True); parser.add_argument("--log-dir",required=True)
    parser.add_argument("--policy-file")
    args = parser.parse_args()
    policy = read_json(args.policy_file) if args.policy_file else None
    app = DistributedDeviceAgent(args.agent_id,args.port,args.env_port,args.mcp_port,args.scenario,args.log_dir,policy)
    app.run()
