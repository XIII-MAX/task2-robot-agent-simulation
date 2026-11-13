import argparse
import heapq
import math
import threading
import time

from closed_loop_v2.common import JsonlLog, NetworkClient, start_http_server


class ExecutorAgent:
    def __init__(self, agent_id, port, env_port, wm_port, orchestrator_port, log_dir):
        self.agent_id = agent_id
        self.port = port
        self.env_port = env_port
        self.wm_port = wm_port
        self.orchestrator_port = orchestrator_port
        self.log = JsonlLog(f"{log_dir}/{agent_id}.jsonl")
        self.lock = threading.RLock()
        self.tick = 0
        self.processed_tick = 0
        self.agent = {"id": agent_id, "kind": "ground" if agent_id.startswith("G") else "aerial",
                      "active": True}
        self.known_persons = {}
        self.known_obstacles = {}
        self.current_task = None
        self.completed_tasks = set()
        self.pending_evidence = []
        self.navigation_key = None
        self.navigation_path = []
        self.last_status = "starting"
        self.partition = False
        self.env = NetworkClient(agent_id, f"{log_dir}/messages_{agent_id}.jsonl",
                                 tick_source=lambda: self.tick)
        self.wm = NetworkClient(agent_id, f"{log_dir}/messages_{agent_id}.jsonl",
                                tick_source=lambda: self.tick,
                                partition_source=lambda: self.partition)
        self.orchestrator = NetworkClient(agent_id, f"{log_dir}/messages_{agent_id}.jsonl",
                                          tick_source=lambda: self.tick,
                                          partition_source=lambda: self.partition)

    def handle(self, method, path, payload):
        with self.lock:
            if path == "/health":
                return 200, {"ok": True, "agent_id": self.agent_id, "tick": self.tick,
                             "processed_tick": self.processed_tick,
                             "active": self.agent.get("active", False),
                             "current_task": self.current_task["id"] if self.current_task else None}
            if path == "/task" and method == "POST":
                return 200, self.accept_task(payload)
            if path == "/cancel" and method == "POST":
                task_id = payload["task_id"]
                if self.current_task and self.current_task["id"] == task_id:
                    self.current_task = None
                    self.log.write(event="task_cancelled", tick=self.tick, task_id=task_id)
                return 200, {"ok": True}
            if path == "/local_state" and method == "GET":
                return 200, {"agent": self.agent, "current_task": self.current_task,
                             "known_persons": list(self.known_persons.values()),
                             "known_obstacles": list(self.known_obstacles.values()),
                             "completed_tasks": list(self.completed_tasks)}
            return 404, {"error": "not_found"}

    def accept_task(self, task):
        if not self.agent.get("active", False):
            return {"accepted": False, "reason": "agent_inactive"}
        if self.pending_evidence:
            return {"accepted": False, "reason": "evidence_pending"}
        if self.current_task and self.current_task["id"] != task["id"]:
            self.log.write(event="task_rejected", tick=self.tick, task_id=task["id"], reason="busy")
            return {"accepted": False, "reason": "busy"}
        if task["kind"] == "rescue" and self.agent["kind"] != "ground":
            self.log.write(event="task_rejected", tick=self.tick, task_id=task["id"],
                           reason="capability")
            return {"accepted": False, "reason": "capability"}
        if task["id"] in self.completed_tasks:
            return {"accepted": False, "reason": "already_completed"}
        is_new = self.current_task is None
        self.current_task = dict(task)
        self.current_task.setdefault("waypoint_index", 0)
        self.last_status = "accepted"
        self.log.write(event="task_accepted" if is_new else "task_updated", tick=self.tick,
                       task_id=task["id"], version=task["version"], kind=task["kind"])
        return {"accepted": True, "agent_id": self.agent_id, "task_id": task["id"],
                "version": task["version"]}

    def target(self):
        task = self.current_task
        if task["kind"] == "search":
            return task["waypoints"][task["waypoint_index"]]
        return task["target"]

    def run(self):
        server = start_http_server(self.port, self)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        while self.tick < 2:
            try:
                sense = self.env.request("POST", self.env_port, "/sense",
                                         {"agent_id": self.agent_id})
                self.tick = sense["tick"]
                self.agent = sense["agent"]
                self.partition = self.env.request("GET", self.env_port, "/partition")["blocked"]
                self.orchestrator.request("POST", self.orchestrator_port, "/register", {
                    "agent_id": self.agent_id, "port": self.port, "kind": self.agent["kind"],
                    "capabilities": ["search", "verify", "rescue"] if self.agent["kind"] == "ground"
                                    else ["search", "verify"]})
                break
            except Exception:
                time.sleep(0.05)
        while True:
            try:
                sense = self.env.request("POST", self.env_port, "/sense",
                                         {"agent_id": self.agent_id})
                tick = sense["tick"]
                if tick == self.tick:
                    time.sleep(0.005)
                    continue
                self.tick = tick
                self.partition = self.env.request("GET", self.env_port, "/partition")["blocked"]
                self.agent = sense["agent"]
                for person in sense["persons"]:
                    self.known_persons[person["id"]] = person
                for obstacle in sense["obstacles"]:
                    self.known_obstacles[obstacle["id"]] = obstacle
                self.publish_observation(sense)
                self.flush_evidence()
                if self.agent["active"] and self.current_task and not self.pending_evidence:
                    self.execute_current()
                self.publish_status()
                self.processed_tick = self.tick
            except Exception as exc:
                self.log.write(event="loop_error", tick=self.tick, error=str(exc))
                time.sleep(0.02)

    def publish_observation(self, sense):
        payload = {"tick": self.tick, "agent": self.agent,
                   "persons": list(self.known_persons.values()),
                   "obstacles": list(self.known_obstacles.values())}
        try:
            self.wm.request("POST", self.wm_port, "/observation", payload)
        except Exception:
            pass
        if self.agent.get("last_distance", 0) > 0:
            try:
                self.wm.request("POST", self.wm_port, "/feedback", {
                    "tick": self.tick, "agent_id": self.agent_id, "kind": self.agent["kind"],
                    "distance": self.agent["last_distance"], "duration": 1,
                    "active": self.agent["active"]})
            except Exception:
                pass

    @staticmethod
    def point_blocked(x, y, obstacles, margin=7):
        return any(o["x1"]-margin <= x <= o["x2"]+margin and
                   o["y1"]-margin <= y <= o["y2"]+margin for o in obstacles)

    def plan_local_path(self, target):
        if self.agent["kind"] == "aerial":
            return [target]
        grid = 25
        obstacles = list(self.known_obstacles.values())
        start = (max(1, min(39, round(self.agent["x"]/grid))),
                 max(1, min(39, round(self.agent["y"]/grid))))
        goal = (max(1, min(39, round(target[0]/grid))),
                max(1, min(39, round(target[1]/grid))))
        open_heap = [(0, start)]
        came_from = {start: None}
        cost = {start: 0}
        directions = [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]
        while open_heap:
            _, node = heapq.heappop(open_heap)
            if node == goal:
                break
            for dx, dy in directions:
                nxt = (node[0]+dx, node[1]+dy)
                if not (1 <= nxt[0] <= 39 and 1 <= nxt[1] <= 39):
                    continue
                if nxt != goal and self.point_blocked(nxt[0]*grid, nxt[1]*grid, obstacles):
                    continue
                new_cost = cost[node] + math.hypot(dx, dy)
                if new_cost < cost.get(nxt, float("inf")):
                    cost[nxt] = new_cost
                    priority = new_cost + math.hypot(goal[0]-nxt[0], goal[1]-nxt[1])
                    heapq.heappush(open_heap, (priority, nxt))
                    came_from[nxt] = node
        if goal not in came_from:
            return [target]
        path = []
        node = goal
        while node is not None:
            path.append([node[0]*grid, node[1]*grid])
            node = came_from[node]
        path.reverse()
        path.append(list(target))
        return path[1:]

    def navigation_target(self, final_target):
        task = self.current_task
        key = (task["id"], task.get("waypoint_index", 0), len(self.known_obstacles))
        if key != self.navigation_key or not self.navigation_path:
            self.navigation_key = key
            self.navigation_path = self.plan_local_path(final_target)
            self.log.write(event="local_path_planned", tick=self.tick, task_id=task["id"],
                           known_obstacles=len(self.known_obstacles),
                           path_points=len(self.navigation_path))
        while self.navigation_path and math.hypot(
                self.agent["x"]-self.navigation_path[0][0],
                self.agent["y"]-self.navigation_path[0][1]) < 13:
            self.navigation_path.pop(0)
        return self.navigation_path[0] if self.navigation_path else final_target

    def execute_current(self):
        task = self.current_task
        target = self.target()
        distance = math.hypot(self.agent["x"]-target[0], self.agent["y"]-target[1])
        if distance > 16:
            navigation_target = self.navigation_target(target)
            result = self.env.request("POST", self.env_port, "/move", {
                "agent_id": self.agent_id, "target": navigation_target})
            self.agent = result["agent"]
            self.last_status = "local_avoidance" if result.get("avoidance") else "moving"
            return
        result = self.env.request("POST", self.env_port, "/execute", {
            "agent_id": self.agent_id, "action": task["kind"], "task_id": task["id"],
            "person_id": task.get("person_id"), "target": target,
            "waypoint_index": task.get("waypoint_index", 0)})
        self.last_status = task["kind"]
        if not result.get("ok"):
            self.log.write(event="execution_rejected", tick=self.tick, task_id=task["id"],
                           reason=result.get("reason"))
            return
        if not result.get("complete"):
            return
        if task["kind"] == "search" and task["waypoint_index"]+1 < len(task["waypoints"]):
            task["waypoint_index"] += 1
            self.log.write(event="search_waypoint_completed", tick=self.tick,
                           task_id=task["id"], waypoint_index=task["waypoint_index"])
            return
        evidence = {"evidence_id": f"E-{task['id']}", "task_id": task["id"],
                    "agent_id": self.agent_id, "kind": task["kind"],
                    "person_id": task.get("person_id"), "completed_tick": self.tick,
                    "version": task["version"]}
        self.pending_evidence.append(evidence)
        self.completed_tasks.add(task["id"])
        self.current_task = None
        self.last_status = "evidence_pending"
        self.log.write(event="environment_completion_evidence", tick=self.tick,
                       **evidence)

    def flush_evidence(self):
        while self.pending_evidence:
            evidence = self.pending_evidence[0]
            try:
                response = self.orchestrator.request("POST", self.orchestrator_port,
                                                     "/evidence", evidence)
                if not response.get("accepted"):
                    return
                status = "rescued" if evidence["kind"] == "rescue" else evidence["kind"]
                self.wm.request("POST", self.wm_port, "/task_event", {
                    "tick": self.tick, "task_id": evidence["task_id"], "status": status,
                    "person_id": evidence.get("person_id")})
                self.pending_evidence.pop(0)
                self.log.write(event="evidence_acknowledged", tick=self.tick,
                               evidence_id=evidence["evidence_id"])
            except Exception:
                return

    def publish_status(self):
        payload = {"tick": self.tick, "agent": self.agent,
                   "current_task": self.current_task["id"] if self.current_task else None,
                   "task_version": self.current_task["version"] if self.current_task else None,
                   "status": self.last_status,
                   "known_persons": list(self.known_persons.values()),
                   "known_obstacles": list(self.known_obstacles.values()),
                   "pending_evidence": len(self.pending_evidence)}
        try:
            self.orchestrator.request("POST", self.orchestrator_port, "/status", payload)
        except Exception:
            pass


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--agent-id", required=True)
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--env-port", type=int, required=True)
    parser.add_argument("--wm-port", type=int, required=True)
    parser.add_argument("--orchestrator-port", type=int, required=True)
    parser.add_argument("--log-dir", required=True)
    args = parser.parse_args()
    app = ExecutorAgent(args.agent_id, args.port, args.env_port, args.wm_port,
                        args.orchestrator_port, args.log_dir)
    app.run()
