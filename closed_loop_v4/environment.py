import argparse
import math
import random
import threading
from collections import defaultdict

from closed_loop_v2.common import JsonlLog, start_http_server
from closed_loop_v4.scenarios import load_scenario


class GenericEnvironment:
    def __init__(self, port, seed, scenario_name, condition, log_dir, scenario_config=None):
        self.port = port
        self.seed = seed
        self.scenario = scenario_config or load_scenario(scenario_name)
        self.condition = condition
        self.rng = random.Random(seed)
        self.log = JsonlLog(f"{log_dir}/environment.jsonl")
        self.lock = threading.RLock()
        self.tick = 0
        self.buildings = [
            {"id": "B1", "x1": 190, "y1": 180, "x2": 285, "y2": 410},
            {"id": "B2", "x1": 440, "y1": 540, "x2": 555, "y2": 760},
            {"id": "B3", "x1": 690, "y1": 160, "x2": 795, "y2": 390},
            {"id": "B4", "x1": 710, "y1": 650, "x2": 850, "y2": 790}]
        self.dynamic_obstacles = []
        self.area = self.scenario.get("area",[1000,1000])
        if "buildings" in self.scenario:
            self.buildings = self.scenario["buildings"]
        starts = self.scenario.get("starts",[(70,70),(170,70),(270,70),(370,70),(570,70),(670,70),(770,70),(870,70)])
        self.agents = {}
        ground_count = self.scenario.get("ground_count", 4)
        for i, (x,y) in enumerate(starts):
            kind = "ground" if i < ground_count else "aerial"
            agent_id = f"G{i+1}" if kind == "ground" else f"U{i-ground_count+1}"
            self.agents[agent_id] = {"id": agent_id, "kind": kind, "x": x, "y": y,
                "energy": 100.0, "active": True, "speed_factor": self.rng.uniform(.88,1.12),
                "last_distance": 0.0, "last_blocked": False, "last_action": "idle",
                "capabilities": self.scenario[kind+"_actions"]}
        self.objects = {}
        positions = self.scenario.get("object_positions",[])
        for i in range(self.scenario["object_count"]):
            if positions:
                x,y = positions[i]
            else:
                while True:
                    x,y = self.rng.uniform(100,self.area[0]-70), self.rng.uniform(80,self.area[1]-70)
                    if not self.inside_building(x,y):
                        break
            object_id = f"{self.scenario['object_prefix']}{i+1}"
            self.objects[object_id] = {"id": object_id, "label": self.scenario["object_label"],
                "x": x, "y": y, "completed_actions": [], "completed": False}
        self.tasks = {}
        self.operations = defaultdict(float)
        self.operation_owners = {}
        self.operation_participants = defaultdict(set)
        self.log.write(event="initialized", tick=0, scenario=self.scenario["scenario_id"],
                       condition=condition, objects=list(self.objects))

    def inside_building(self,x,y):
        return any(o["x1"] <= x <= o["x2"] and o["y1"] <= y <= o["y2"] for o in self.buildings)

    def public_agent(self,agent):
        return {k:(round(v,4) if isinstance(v,float) else list(v) if isinstance(v,list) else v)
                for k,v in agent.items() if k != "speed_factor"}

    def collision(self,agent,x,y):
        if not (5 <= x <= self.area[0]-5 and 5 <= y <= self.area[1]-5):
            return True
        if agent["kind"] == "aerial":
            return False
        return any(o["x1"]-4 <= x <= o["x2"]+4 and o["y1"]-4 <= y <= o["y2"]+4
                   for o in self.buildings+self.dynamic_obstacles)

    def handle(self,method,path,payload):
        with self.lock:
            if path == "/health":
                return 200,{"ok":True,"tick":self.tick,"scenario":self.scenario["scenario_id"]}
            if path == "/public_config":
                return 200,{k:v for k,v in self.scenario.items() if k != "objects"}
            if path == "/step" and method == "POST":
                self.tick += 1
                if self.condition == "mixed" and self.tick == 45:
                    self.dynamic_obstacles.append({"id":"ROAD_CLOSURE","x1":320,"y1":450,"x2":650,"y2":475})
                    self.log.write(event="environment_changed",tick=self.tick,change="road_closure")
                if self.condition == "mixed" and self.tick == 75:
                    self.agents["U1"]["active"] = False
                    self.log.write(event="agent_failed",tick=self.tick,agent_id="U1")
                return 200,{"tick":self.tick}
            if path == "/partition":
                return 200,{"blocked":self.condition == "mixed" and 95 <= self.tick < 120}
            if path == "/sense" and method == "POST":
                return 200,self.sense(payload["agent_id"])
            if path == "/move" and method == "POST":
                return 200,self.move(payload)
            if path == "/register_task" and method == "POST":
                task = payload["task"]
                self.tasks[task["id"]] = {"task":task,"status":"pending"}
                return 200,{"ok":True}
            if path == "/execute" and method == "POST":
                return 200,self.execute(payload)
            if path == "/release_task" and method == "POST":
                task_id = payload["task_id"]
                for key in list(self.operation_owners):
                    if key[0] == task_id:
                        del self.operation_owners[key]
                        self.operations.pop(key,None)
                for key in list(self.operation_participants):
                    if key[0] == task_id:
                        del self.operation_participants[key]
                for key in list(self.operations):
                    if key[0] == task_id:
                        self.operations.pop(key,None)
                if task_id in self.tasks and self.tasks[task_id]["status"] != "completed":
                    self.tasks[task_id]["status"] = "pending"
                self.log.write(event="operation_ownership_released",tick=self.tick,task_id=task_id)
                return 200,{"ok":True}
            if path == "/snapshot":
                return 200,self.snapshot()
            return 404,{"error":"not_found"}

    def sense(self,agent_id):
        agent = self.agents[agent_id]
        radius = 120 if agent["kind"] == "ground" else 165
        objects = [dict(o) for o in self.objects.values()
                   if math.hypot(agent["x"]-o["x"],agent["y"]-o["y"]) <= radius and not o["completed"]]
        obstacles = []
        for obstacle in self.buildings+self.dynamic_obstacles:
            cx,cy = (obstacle["x1"]+obstacle["x2"])/2,(obstacle["y1"]+obstacle["y2"])/2
            if math.hypot(agent["x"]-cx,agent["y"]-cy) <= 230:
                obstacles.append(dict(obstacle))
        return {"tick":self.tick,"agent":self.public_agent(agent),"objects":objects,
                "obstacles":obstacles,"sense_radius":radius}

    def move(self,payload):
        agent = self.agents[payload["agent_id"]]
        agent["last_distance"] = 0.0
        if not agent["active"]:
            return {"ok":False,"reason":"agent_inactive","agent":self.public_agent(agent)}
        tx,ty = payload["target"]
        dx,dy = tx-agent["x"],ty-agent["y"]
        distance = math.hypot(dx,dy)
        if distance < .001:
            return {"ok":True,"agent":self.public_agent(agent),"arrived":True}
        step = min((10 if agent["kind"] == "ground" else 16)*agent["speed_factor"],distance)
        angle = math.atan2(dy,dx)
        chosen = None
        for offset in (0,.55,-.55,1.05,-1.05,1.57,-1.57):
            nx,ny = agent["x"]+step*math.cos(angle+offset),agent["y"]+step*math.sin(angle+offset)
            if not self.collision(agent,nx,ny):
                chosen = nx,ny,offset
                break
        if chosen is None:
            agent["last_blocked"] = True
            return {"ok":False,"reason":"local_collision","agent":self.public_agent(agent)}
        nx,ny,offset = chosen
        actual = math.hypot(nx-agent["x"],ny-agent["y"])
        agent["x"],agent["y"] = nx,ny
        agent["last_distance"] = actual
        agent["last_blocked"] = abs(offset) > 0
        agent["last_action"] = "move"
        agent["energy"] = max(0,agent["energy"]-actual*(.006 if agent["kind"] == "ground" else .009))
        return {"ok":True,"agent":self.public_agent(agent),"avoidance":abs(offset)>0,
                "arrived":math.hypot(tx-nx,ty-ny) <= 12}

    def execute(self,payload):
        agent = self.agents[payload["agent_id"]]
        task_id = payload["task_id"]
        if not agent["active"]:
            return {"ok":False,"reason":"agent_inactive"}
        if task_id not in self.tasks:
            return {"ok":False,"reason":"unknown_task"}
        record = self.tasks[task_id]
        task = record["task"]
        if record["status"] == "completed":
            return {"ok":True,"complete":True,"progress":task.get("team_size",1),"required":task.get("team_size",1),
                    "participants":record.get("participants",[]),"agent":self.public_agent(agent)}
        if task["action"] not in agent["capabilities"]:
            return {"ok":False,"reason":"capability_denied"}
        if any(self.tasks.get(dep,{}).get("status") != "completed" for dep in task.get("depends_on",[])):
            return {"ok":False,"reason":"dependency_not_met"}
        if math.hypot(agent["x"]-task["target"][0],agent["y"]-task["target"][1]) > 22:
            return {"ok":False,"reason":"out_of_range"}
        team_size = task.get("team_size",1)
        waypoint = task.get("waypoint_index",0)
        required = self.scenario["action_durations"][task["action"]]
        if team_size > 1:
            participants = self.operation_participants[(task_id,waypoint)]
            participants.add(agent["id"])
            progress_key = (task_id,agent["id"],waypoint)
            self.operations[progress_key] += 1
            complete = (len(participants) >= team_size and
                        all(self.operations[(task_id,member,waypoint)] >= required for member in participants))
            progress = len(participants)
        else:
            owner_key = (task_id,waypoint)
            if self.operation_owners.get(owner_key,agent["id"]) != agent["id"]:
                return {"ok":False,"reason":"operation_owned_by_other"}
            self.operation_owners[owner_key] = agent["id"]
            self.operations[owner_key] += 1
            complete = self.operations[owner_key] >= required
            progress = self.operations[owner_key]
        agent["last_action"] = task["action"]
        if complete:
            record["status"] = "completed"
            record["completed_tick"] = self.tick
            record["completion_agent"] = agent["id"]
            record["participants"] = sorted(self.operation_participants.get((task_id,waypoint),{agent["id"]}))
            if task.get("object_id"):
                obj = self.objects[task["object_id"]]
                if task["action"] not in obj["completed_actions"]:
                    obj["completed_actions"].append(task["action"])
                if task["action"] == "transport":
                    obj["x"],obj["y"] = task["target"]
                terminals = self.scenario.get("object_terminal_actions",[self.scenario["chain"][-1]])
                if all(action in obj["completed_actions"] for action in terminals):
                    obj["completed"] = True
            self.log.write(event="environment_task_completed",tick=self.tick,task_id=task_id,
                           action=task["action"],agent_id=agent["id"],object_id=task.get("object_id"),
                           team_size=team_size,participants=record["participants"])
        return {"ok":True,"complete":complete,"progress":progress,"required":required,
                "team_size":team_size,"participants":sorted(self.operation_participants.get((task_id,waypoint),[])),
                "agent":self.public_agent(agent)}

    def snapshot(self):
        return {"tick":self.tick,"scenario":self.scenario["scenario_id"],"condition":self.condition,
                "area":self.area,
                "agents":[self.public_agent(a) for a in self.agents.values()],
                "objects":[dict(o) for o in self.objects.values()],"buildings":self.buildings,
                "dynamic_obstacles":self.dynamic_obstacles,
                "tasks":{k:dict(status=v["status"],completed_tick=v.get("completed_tick"),
                               completion_agent=v.get("completion_agent")) for k,v in self.tasks.items()}}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port",type=int,required=True)
    parser.add_argument("--seed",type=int,required=True)
    parser.add_argument("--scenario",required=True)
    parser.add_argument("--condition",default="nominal")
    parser.add_argument("--log-dir",required=True)
    args = parser.parse_args()
    app = GenericEnvironment(args.port,args.seed,args.scenario,args.condition,args.log_dir)
    start_http_server(args.port,app).serve_forever()
