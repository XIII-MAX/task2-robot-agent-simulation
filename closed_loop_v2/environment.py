import argparse
import math
import random
import threading
from collections import defaultdict

from closed_loop_v2.common import JsonlLog, start_http_server


class CityEnvironment:
    def __init__(self, port, seed, scenario, log_dir):
        self.port = port
        self.seed = seed
        self.scenario = scenario
        self.rng = random.Random(seed)
        self.log = JsonlLog(f"{log_dir}/environment.jsonl")
        self.lock = threading.RLock()
        self.tick = 0
        self.buildings = [
            {"id": "B1", "x1": 190, "y1": 180, "x2": 285, "y2": 410},
            {"id": "B2", "x1": 440, "y1": 540, "x2": 555, "y2": 760},
            {"id": "B3", "x1": 690, "y1": 160, "x2": 795, "y2": 390},
            {"id": "B4", "x1": 710, "y1": 650, "x2": 850, "y2": 790},
        ]
        self.dynamic_obstacles = []
        starts = [(70, 70), (170, 70), (270, 70), (370, 70),
                  (570, 70), (670, 70), (770, 70), (870, 70)]
        self.agents = {}
        for i, (x, y) in enumerate(starts):
            kind = "ground" if i < 4 else "aerial"
            agent_id = f"G{i+1}" if kind == "ground" else f"U{i-3}"
            self.agents[agent_id] = {
                "id": agent_id, "kind": kind, "x": x, "y": y, "energy": 100.0,
                "active": True, "speed_factor": self.rng.uniform(0.88, 1.12),
                "last_distance": 0.0, "last_blocked": False, "last_action": "idle",
            }
        self.persons = {}
        for i in range(6):
            while True:
                x, y = self.rng.uniform(100, 930), self.rng.uniform(140, 930)
                if not self.inside_any_building(x, y):
                    break
            self.persons[f"P{i+1}"] = {
                "id": f"P{i+1}", "x": x, "y": y, "verified": False, "rescued": False,
            }
        self.operations = defaultdict(float)
        self.operation_owners = {}
        self.log.write(event="initialized", seed=seed, scenario=scenario,
                       agents=list(self.agents), persons=list(self.persons))

    def inside_any_building(self, x, y, margin=0):
        return any(o["x1"]-margin <= x <= o["x2"]+margin and
                   o["y1"]-margin <= y <= o["y2"]+margin for o in self.buildings)

    def collision(self, agent, x, y):
        if not (5 <= x <= 995 and 5 <= y <= 995):
            return True
        if agent["kind"] == "aerial":
            return False
        obstacles = self.buildings + self.dynamic_obstacles
        return any(o["x1"]-4 <= x <= o["x2"]+4 and
                   o["y1"]-4 <= y <= o["y2"]+4 for o in obstacles)

    def public_agent(self, agent):
        return {k: (round(v, 4) if isinstance(v, float) else v)
                for k, v in agent.items() if k != "speed_factor"}

    def handle(self, method, path, payload):
        with self.lock:
            if path == "/health":
                return 200, {"ok": True, "service": "environment", "tick": self.tick}
            if path == "/step" and method == "POST":
                self.tick += 1
                if self.scenario in ("mixed", "partition") and self.tick == 45:
                    self.dynamic_obstacles.append(
                        {"id": "ROAD_CLOSURE", "x1": 320, "y1": 450, "x2": 650, "y2": 475})
                    self.log.write(event="environment_changed", tick=self.tick,
                                   change="road_closure")
                if self.scenario in ("mixed", "dropout") and self.tick == 75:
                    self.agents["U1"]["active"] = False
                    self.log.write(event="agent_failed", tick=self.tick, agent_id="U1")
                return 200, {"tick": self.tick}
            if path == "/partition" and method == "GET":
                return 200, {"blocked": self.scenario in ("mixed", "partition") and 95 <= self.tick < 120}
            if path == "/sense" and method == "POST":
                return 200, self.sense(payload["agent_id"])
            if path == "/move" and method == "POST":
                return 200, self.move(payload)
            if path == "/execute" and method == "POST":
                return 200, self.execute(payload)
            if path == "/release_task" and method == "POST":
                task_id = payload["task_id"]
                released = []
                for key in list(self.operation_owners):
                    if key[0] == task_id:
                        released.append({"waypoint_index": key[1], "old_owner": self.operation_owners[key]})
                        del self.operation_owners[key]
                        self.operations.pop(key, None)
                self.log.write(event="operation_ownership_released", tick=self.tick,
                               task_id=task_id, reason=payload.get("reason"), released=released)
                return 200, {"ok": True, "released": released}
            if path == "/snapshot" and method == "GET":
                return 200, self.snapshot()
            return 404, {"error": "not_found"}

    def sense(self, agent_id):
        agent = self.agents[agent_id]
        radius = 120 if agent["kind"] == "ground" else 165
        persons = []
        for person in self.persons.values():
            distance = math.hypot(agent["x"]-person["x"], agent["y"]-person["y"])
            if distance <= radius and not person["rescued"]:
                persons.append(dict(person))
        obstacles = []
        for obstacle in self.buildings + self.dynamic_obstacles:
            cx, cy = (obstacle["x1"]+obstacle["x2"])/2, (obstacle["y1"]+obstacle["y2"])/2
            if math.hypot(agent["x"]-cx, agent["y"]-cy) <= 230:
                obstacles.append(dict(obstacle))
        return {"tick": self.tick, "agent": self.public_agent(agent),
                "persons": persons, "obstacles": obstacles, "sense_radius": radius}

    def move(self, payload):
        agent = self.agents[payload["agent_id"]]
        agent["last_distance"] = 0.0
        agent["last_blocked"] = False
        if not agent["active"]:
            return {"ok": False, "reason": "agent_inactive", "agent": self.public_agent(agent)}
        tx, ty = payload["target"]
        dx, dy = tx-agent["x"], ty-agent["y"]
        distance = math.hypot(dx, dy)
        if distance < 0.001:
            return {"ok": True, "agent": self.public_agent(agent), "arrived": True}
        nominal = (10 if agent["kind"] == "ground" else 16) * agent["speed_factor"]
        step = min(nominal, distance)
        base_angle = math.atan2(dy, dx)
        chosen = None
        for offset in (0, 0.55, -0.55, 1.05, -1.05, 1.57, -1.57):
            nx = agent["x"] + step * math.cos(base_angle + offset)
            ny = agent["y"] + step * math.sin(base_angle + offset)
            if not self.collision(agent, nx, ny):
                chosen = nx, ny, offset
                break
        if chosen is None:
            agent["last_blocked"] = True
            agent["last_action"] = "blocked"
            return {"ok": False, "reason": "local_collision", "agent": self.public_agent(agent)}
        nx, ny, offset = chosen
        actual = math.hypot(nx-agent["x"], ny-agent["y"])
        agent["x"], agent["y"] = nx, ny
        agent["last_distance"] = actual
        agent["last_blocked"] = abs(offset) > 0
        agent["last_action"] = "move"
        agent["energy"] = max(0, agent["energy"] - actual * (0.006 if agent["kind"] == "ground" else 0.009))
        if agent["energy"] <= 0:
            agent["active"] = False
        return {"ok": True, "agent": self.public_agent(agent), "avoidance": abs(offset) > 0,
                "arrived": math.hypot(tx-nx, ty-ny) <= 12}

    def execute(self, payload):
        agent = self.agents[payload["agent_id"]]
        action, task_id = payload["action"], payload["task_id"]
        if not agent["active"]:
            return {"ok": False, "reason": "agent_inactive"}
        if action in ("verify", "rescue"):
            person = self.persons.get(payload["person_id"])
            if not person or person["rescued"]:
                return {"ok": False, "reason": "invalid_person"}
            if math.hypot(agent["x"]-person["x"], agent["y"]-person["y"]) > 24:
                return {"ok": False, "reason": "out_of_range"}
            if action == "rescue" and agent["kind"] != "ground":
                return {"ok": False, "reason": "capability_denied"}
            if action == "rescue" and not person["verified"]:
                return {"ok": False, "reason": "dependency_not_met"}
        elif action == "search":
            if math.hypot(agent["x"]-payload["target"][0], agent["y"]-payload["target"][1]) > 20:
                return {"ok": False, "reason": "out_of_range"}
        else:
            return {"ok": False, "reason": "unknown_action"}
        owner_key = (task_id, payload.get("waypoint_index", 0))
        if self.operation_owners.get(owner_key, agent["id"]) != agent["id"]:
            return {"ok": False, "reason": "operation_owned_by_other"}
        self.operation_owners[owner_key] = agent["id"]
        self.operations[owner_key] += 1
        required = {"search": 1, "verify": 2, "rescue": 4}[action]
        complete = self.operations[owner_key] >= required
        agent["last_action"] = action
        if complete and action == "verify":
            person["verified"] = True
        if complete and action == "rescue":
            person["rescued"] = True
            self.log.write(event="person_rescued", tick=self.tick,
                           person_id=person["id"], agent_id=agent["id"], task_id=task_id)
        return {"ok": True, "complete": complete, "progress": self.operations[owner_key],
                "required": required, "agent": self.public_agent(agent)}

    def snapshot(self):
        return {"tick": self.tick, "scenario": self.scenario, "seed": self.seed,
                "agents": [self.public_agent(a) for a in self.agents.values()],
                "persons": [dict(p) for p in self.persons.values()],
                "buildings": self.buildings, "dynamic_obstacles": self.dynamic_obstacles}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--scenario", default="nominal")
    parser.add_argument("--log-dir", required=True)
    args = parser.parse_args()
    app = CityEnvironment(args.port, args.seed, args.scenario, args.log_dir)
    start_http_server(args.port, app).serve_forever()
