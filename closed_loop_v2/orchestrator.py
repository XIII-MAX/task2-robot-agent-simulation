import argparse
import itertools
import math
import threading
import time

from closed_loop_v2.common import JsonlLog, NetworkClient, start_http_server


class OrchestratorAgent:
    def __init__(self, port, env_port, wm_port, method, log_dir):
        self.port = port
        self.env_port = env_port
        self.wm_port = wm_port
        self.method = method
        self.log = JsonlLog(f"{log_dir}/orchestrator.jsonl")
        self.decision_log = JsonlLog(f"{log_dir}/decisions.jsonl")
        self.lock = threading.RLock()
        self.tick = 0
        self.processed_tick = 0
        self.goal = None
        self.agents = {}
        self.agent_ports = {}
        self.tasks = {}
        self.known_persons = {}
        self.evidence = set()
        self.partition = False
        self.last_plan_tick = -10
        self.needs_plan = True
        self.decision_count = 0
        self.replan_count = 0
        self.takeover_count = 0
        self.last_decision = None
        self.env = NetworkClient("orchestrator", f"{log_dir}/messages_orchestrator.jsonl",
                                 tick_source=lambda: self.tick)
        self.wm = NetworkClient("orchestrator", f"{log_dir}/messages_orchestrator.jsonl",
                                tick_source=lambda: self.tick,
                                partition_source=lambda: self.partition)
        self.agent_clients = {}
        self.create_search_tasks()

    def create_search_tasks(self):
        for row in range(4):
            for col in range(2):
                index = row*2+col
                cx, cy = 250+500*col, 125+250*row
                waypoints = [[cx-125, cy-65], [cx+125, cy-65],
                             [cx-125, cy+65], [cx+125, cy+65]]
                task = {"id": f"S{index+1}", "kind": "search", "target": [cx, cy],
                        "waypoints": waypoints, "status": "pending", "version": 1,
                        "assigned_agent": None, "created_tick": 0, "priority": 1}
                self.tasks[task["id"]] = task

    def client_for(self, agent_id):
        if agent_id not in self.agent_clients:
            self.agent_clients[agent_id] = NetworkClient(
                "orchestrator", f"{str(self.wm.log.path)}", tick_source=lambda: self.tick,
                partition_source=lambda: self.partition)
        return self.agent_clients[agent_id]

    def handle(self, method, path, payload):
        with self.lock:
            if path == "/health":
                return 200, {"ok": True, "service": "orchestrator", "tick": self.tick,
                             "processed_tick": self.processed_tick,
                             "registered_agents": len(self.agents)}
            if path == "/goal" and method == "POST":
                self.goal = {"text": payload["text"], "objective": "search_and_rescue",
                             "area": [1000, 1000], "constraints": ["capability", "dependency", "unique_owner"]}
                self.needs_plan = True
                self.log.write(event="goal_understood", goal=self.goal, parser="structured_rule_parser")
                return 200, {"accepted": True, "goal": self.goal}
            if path == "/register" and method == "POST":
                self.agent_ports[payload["agent_id"]] = payload["port"]
                self.agents.setdefault(payload["agent_id"], {"id": payload["agent_id"],
                                                            "kind": payload["kind"]})
                self.needs_plan = True
                self.log.write(event="agent_registered", tick=self.tick, **payload)
                return 200, {"ok": True}
            if path == "/status" and method == "POST":
                self.receive_status(payload)
                return 200, {"ok": True}
            if path == "/evidence" and method == "POST":
                return 200, self.receive_evidence(payload)
            if path == "/state" and method == "GET":
                return 200, self.state()
            return 404, {"error": "not_found"}

    def receive_status(self, payload):
        agent_id = payload["agent"]["id"]
        previous = self.agents.get(agent_id, {})
        was_active = previous.get("active", True)
        self.agents[agent_id] = {**payload["agent"], "current_task": payload["current_task"],
                                 "status": payload["status"], "last_tick": payload["tick"],
                                 "pending_evidence": payload["pending_evidence"]}
        if was_active and not payload["agent"]["active"]:
            self.release_agent_tasks(agent_id, "agent_failed")
            self.needs_plan = True
        for person in payload["known_persons"]:
            if person["id"] not in self.known_persons:
                self.known_persons[person["id"]] = dict(person)
                task_id = f"V-{person['id']}"
                self.tasks[task_id] = {"id": task_id, "kind": "verify", "target": [person["x"], person["y"]],
                                       "person_id": person["id"], "status": "pending", "version": 1,
                                       "assigned_agent": None, "created_tick": self.tick, "priority": 3}
                self.log.write(event="person_reported_and_task_created", tick=payload["tick"],
                               orchestrator_tick=self.tick, person_id=person["id"],
                               source_agent=agent_id, task_id=task_id)
                self.needs_plan = True
        if payload["current_task"] is None and payload["pending_evidence"] == 0:
            for task in self.tasks.values():
                if (task["status"] == "assigned" and task["assigned_agent"] == agent_id and
                        self.tick - task.get("assigned_tick", self.tick) > 20):
                    self.release_task(task, "execution_timeout")
                    self.needs_plan = True

    def receive_evidence(self, evidence):
        if evidence["evidence_id"] in self.evidence:
            return {"accepted": True, "duplicate": True}
        task = self.tasks.get(evidence["task_id"])
        if not task:
            return {"accepted": False, "reason": "unknown_task"}
        self.evidence.add(evidence["evidence_id"])
        task["status"] = "completed"
        task["completed_tick"] = evidence["completed_tick"]
        task["completion_agent"] = evidence["agent_id"]
        self.log.write(event="completion_evidence_accepted", **evidence)
        if evidence["kind"] == "verify":
            person_id = evidence["person_id"]
            self.known_persons[person_id]["verified"] = True
            rescue_id = f"R-{person_id}"
            self.tasks[rescue_id] = {"id": rescue_id, "kind": "rescue",
                                     "target": list(task["target"]), "person_id": person_id,
                                     "status": "pending", "version": 1, "assigned_agent": None,
                                     "created_tick": self.tick, "priority": 4,
                                     "depends_on": task["id"]}
            self.log.write(event="dependency_satisfied_rescue_created", tick=self.tick,
                           person_id=person_id, depends_on=task["id"], task_id=rescue_id)
        elif evidence["kind"] == "rescue":
            self.known_persons[evidence["person_id"]]["rescued"] = True
        self.needs_plan = True
        return {"accepted": True}

    def release_agent_tasks(self, agent_id, reason):
        for task in self.tasks.values():
            if task["status"] == "assigned" and task["assigned_agent"] == agent_id:
                self.release_task(task, reason)

    def release_task(self, task, reason):
        old_agent = task["assigned_agent"]
        self.env.request("POST", self.env_port, "/release_task", {
            "task_id": task["id"], "reason": reason, "previous_agent": old_agent})
        task["status"] = "pending"
        task["assigned_agent"] = None
        task["version"] += 1
        self.takeover_count += 1
        self.log.write(event="task_released_for_takeover", tick=self.tick, task_id=task["id"],
                       previous_agent=old_agent, reason=reason, version=task["version"])

    def state(self):
        counts = {}
        for task in self.tasks.values():
            counts[task["status"]] = counts.get(task["status"], 0)+1
        return {"tick": self.tick, "goal": self.goal, "agents": list(self.agents.values()),
                "tasks": list(self.tasks.values()), "known_persons": list(self.known_persons.values()),
                "task_counts": counts, "decision_count": self.decision_count,
                "replan_count": self.replan_count, "takeover_count": self.takeover_count,
                "last_decision": self.last_decision, "method": self.method}

    def idle_agents(self):
        return [a for a in self.agents.values()
                if a.get("active") and not a.get("current_task") and not a.get("pending_evidence")]

    def generate_candidates(self, tasks, agents):
        candidates = []
        seen = set()
        for variant in range(8):
            assignments = {}
            available = dict((a["id"], a) for a in agents)
            ordered_tasks = sorted(tasks, key=lambda t: (-t["priority"], t["id"]))
            if variant % 2:
                ordered_tasks = list(reversed(ordered_tasks))
            for task in ordered_tasks:
                feasible = [a for a in available.values()
                            if task["kind"] != "rescue" or a["kind"] == "ground"]
                if not feasible:
                    continue
                def cost(agent):
                    distance = math.hypot(agent["x"]-task["target"][0], agent["y"]-task["target"][1])
                    type_bias = 0
                    if task["kind"] == "search" and agent["kind"] == "aerial":
                        type_bias = -80 if variant in (1, 3, 5) else 20
                    if task["kind"] in ("verify", "rescue") and agent["kind"] == "ground":
                        type_bias = -30
                    energy_bias = -agent.get("energy", 0) * (variant % 3) * 0.3
                    rotation = ((variant+1)*37 + sum(map(ord, agent["id"]+task["id"])) % 29) * (variant >= 4)
                    return distance + type_bias + energy_bias + rotation
                chosen = min(feasible, key=lambda a: (cost(a), a["id"]))
                assignments[task["id"]] = chosen["id"]
                del available[chosen["id"]]
            key = tuple(sorted(assignments.items()))
            if assignments and key not in seen:
                seen.add(key)
                candidates.append({"id": f"C{len(candidates)+1}", "assignments": assignments})
        return candidates

    def reactive_evaluate(self, candidates, tasks):
        task_map = {t["id"]: t for t in tasks}
        evaluations = []
        for candidate in candidates:
            distance = 0
            for task_id, agent_id in candidate["assignments"].items():
                agent, task = self.agents[agent_id], task_map[task_id]
                distance += math.hypot(agent["x"]-task["target"][0], agent["y"]-task["target"][1])
            evaluations.append({"candidate_id": candidate["id"], "score": distance,
                                "assignments": candidate["assignments"], "current_distance": distance})
        evaluations.sort(key=lambda e: e["score"])
        return evaluations

    def plan(self):
        pending = [t for t in self.tasks.values() if t["status"] == "pending"]
        idle = self.idle_agents()
        if not pending or not idle:
            return
        candidates = self.generate_candidates(pending, idle)
        if not candidates:
            return
        pending_map = {t["id"]: t for t in pending}
        if self.method == "world_model":
            result = self.wm.request("POST", self.wm_port, "/simulate", {
                "tick": self.tick, "tasks": pending, "candidates": candidates})
            evaluations = result["evaluations"]
            selection_reason = "counterfactual_team_score"
            simulation_id = result["simulation_id"]
            model_version = result["model_version"]
        else:
            evaluations = self.reactive_evaluate(candidates, pending)
            selection_reason = "current_state_distance_only"
            simulation_id = None
            model_version = None
        selected = evaluations[0]
        self.decision_count += 1
        if self.tick > 0:
            self.replan_count += 1
        dispatched = []
        for task_id, agent_id in selected["assignments"].items():
            task = pending_map[task_id]
            if task["kind"] == "rescue" and self.agents[agent_id]["kind"] != "ground":
                continue
            task["version"] += 0
            try:
                response = self.client_for(agent_id).request(
                    "POST", self.agent_ports[agent_id], "/task", task)
                if response.get("accepted"):
                    task["status"] = "assigned"
                    task["assigned_agent"] = agent_id
                    task["assigned_tick"] = self.tick
                    dispatched.append({"task_id": task_id, "agent_id": agent_id})
                    self.agents[agent_id]["current_task"] = task_id
                    self.log.write(event="task_dispatch_accepted", tick=self.tick,
                                   task_id=task_id, agent_id=agent_id, version=task["version"])
                else:
                    self.log.write(event="task_dispatch_rejected", tick=self.tick,
                                   task_id=task_id, agent_id=agent_id, reason=response.get("reason"))
            except Exception as exc:
                self.log.write(event="task_dispatch_failed", tick=self.tick,
                               task_id=task_id, agent_id=agent_id, error=str(exc))
        self.last_decision = {"tick": self.tick, "reason": selection_reason,
                              "simulation_id": simulation_id, "model_version": model_version,
                              "candidate_count": len(candidates), "selected": selected,
                              "alternatives": evaluations[1:], "dispatched": dispatched}
        self.decision_log.write(event="joint_plan_selected", **self.last_decision)
        self.last_plan_tick = self.tick
        self.needs_plan = False

    def run(self):
        server = start_http_server(self.port, self)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        while True:
            try:
                sense = self.env.request("GET", self.env_port, "/snapshot")
                tick = sense["tick"]
                self.partition = self.env.request("GET", self.env_port, "/partition")["blocked"]
                if tick != self.tick:
                    self.tick = tick
                    if self.goal and (self.needs_plan or self.tick-self.last_plan_tick >= 8):
                        self.plan()
                    self.processed_tick = self.tick
                else:
                    time.sleep(0.005)
            except Exception as exc:
                self.log.write(event="loop_error", tick=self.tick, error=str(exc))
                time.sleep(0.02)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--env-port", type=int, required=True)
    parser.add_argument("--wm-port", type=int, required=True)
    parser.add_argument("--method", choices=["world_model", "reactive"], required=True)
    parser.add_argument("--log-dir", required=True)
    args = parser.parse_args()
    app = OrchestratorAgent(args.port, args.env_port, args.wm_port, args.method, args.log_dir)
    app.run()
