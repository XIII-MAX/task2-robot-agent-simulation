import argparse
import heapq
import math
import threading
import time

from closed_loop_v2.common import JsonlLog, NetworkClient, start_http_server
from closed_loop_v3.a2a import agent_card, message, task_record
from closed_loop_v3.mcp_adapter import MCPClient


class A2AExecutorAgent:
    def __init__(self,agent_id,port,env_port,mcp_port,orchestrator_port,log_dir):
        self.agent_id = agent_id
        self.port = port
        self.env_port = env_port
        self.orchestrator_port = orchestrator_port
        self.log = JsonlLog(f"{log_dir}/{agent_id}.jsonl")
        self.lock = threading.RLock()
        self.tick = 0
        self.processed_tick = 0
        self.agent = {"id":agent_id,"kind":"ground" if agent_id.startswith("G") else "aerial",
                      "active":True,"capabilities":[]}
        self.known_objects = {}
        self.known_obstacles = {}
        self.current_task = None
        self.completed_tasks = set()
        self.pending_evidence = []
        self.navigation_key = None
        self.navigation_path = []
        self.partition = False
        self.a2a_tasks = {}
        self.env = NetworkClient(agent_id,f"{log_dir}/messages_{agent_id}.jsonl",tick_source=lambda:self.tick)
        self.orch = NetworkClient(agent_id,f"{log_dir}/messages_{agent_id}.jsonl",tick_source=lambda:self.tick,
                                  partition_source=lambda:self.partition)
        self.mcp = MCPClient(agent_id,mcp_port,f"{log_dir}/mcp_calls_{agent_id}.jsonl",
                                  partition_source=lambda:self.partition)

    def handle(self,method,path,payload):
        with self.lock:
            if path == "/health":
                return 200,{"ok":True,"agent_id":self.agent_id,"tick":self.tick,"processed_tick":self.processed_tick,
                            "active":self.agent.get("active",False)}
            if path == "/.well-known/agent-card.json":
                return 200,agent_card(self.agent_id,self.port,self.agent["capabilities"])
            if path == "/rpc" and method == "POST":
                return 200,self.rpc(payload)
            if path == "/register" and method == "POST":
                self.agent["capabilities"] = payload["capabilities"]
                return 200,{"ok":True}
            return 404,{"error":"not_found"}

    def rpc(self,payload):
        request_id = payload.get("id")
        try:
            method = payload["method"]
            params = payload.get("params",{})
            if method == "SendMessage":
                msg = params["message"]
                data = next(p["data"] for p in msg["parts"] if "data" in p)
                accepted,reason = self.accept_task(data)
                state = "TASK_STATE_SUBMITTED" if accepted else "TASK_STATE_REJECTED"
                record = self.a2a_tasks[data["id"]]
                record["history"].append(msg)
                record["status"] = {"state":state,"timestamp":task_record(data["id"],state)["status"]["timestamp"],
                    "message":message(text=reason,task_id=data["id"],role="ROLE_AGENT")}
                result = {"task":record}
            elif method == "GetTask":
                task_id = params["id"]
                if task_id not in self.a2a_tasks:
                    raise ValueError("TaskNotFoundError")
                result = {"task":self.a2a_tasks[task_id]}
            elif method == "ListTasks":
                tasks = list(self.a2a_tasks.values())
                if params.get("status"):
                    tasks = [t for t in tasks if t["status"]["state"] == params["status"]]
                result = {"tasks":tasks}
            elif method == "CancelTask":
                task_id = params["id"]
                if task_id not in self.a2a_tasks:
                    raise ValueError("TaskNotFoundError")
                if self.current_task and self.current_task["id"] == task_id:
                    self.current_task = None
                self.a2a_tasks[task_id]["status"] = {"state":"TASK_STATE_CANCELED"}
                result = {"task":self.a2a_tasks[task_id]}
            else:
                raise ValueError("UnsupportedOperationError")
            self.log.write(event="a2a_request",method=method,request_id=request_id,status="ok")
            return {"jsonrpc":"2.0","id":request_id,"result":result}
        except Exception as exc:
            self.log.write(event="a2a_request",method=payload.get("method"),request_id=request_id,error=str(exc))
            code = -32001 if "TaskNotFound" in str(exc) else -32602
            return {"jsonrpc":"2.0","id":request_id,"error":{"code":code,"message":str(exc)}}

    def accept_task(self,task):
        task_id = task["id"]
        self.a2a_tasks.setdefault(task_id,task_record(task_id,"TASK_STATE_SUBMITTED"))
        if not self.agent.get("active"):
            return False,"执行者已退出"
        if self.pending_evidence:
            return False,"完成证据等待确认"
        if self.current_task and self.current_task["id"] != task_id:
            return False,"正在执行其他任务"
        if task["action"] not in self.agent["capabilities"]:
            return False,"不具备该动作能力"
        if task_id in self.completed_tasks:
            return False,"任务已经完成"
        self.current_task = dict(task)
        self.current_task.setdefault("waypoint_index",0)
        self.a2a_tasks[task_id]["status"] = {"state":"TASK_STATE_WORKING"}
        self.log.write(event="task_accepted",tick=self.tick,task_id=task_id,action=task["action"],
                       version=task["version"],protocol="A2A-1.0")
        return True,"任务已接受"

    def target(self):
        task = self.current_task
        if task.get("waypoints"):
            return task["waypoints"][task["waypoint_index"]]
        return task["target"]

    @staticmethod
    def blocked(x,y,obstacles,margin=7):
        return any(o["x1"]-margin <= x <= o["x2"]+margin and o["y1"]-margin <= y <= o["y2"]+margin
                   for o in obstacles)

    def local_path(self,target):
        if self.agent["kind"] == "aerial":
            return [target]
        grid = 25
        obstacles = list(self.known_obstacles.values())
        start = (max(1,min(39,round(self.agent["x"]/grid))),max(1,min(39,round(self.agent["y"]/grid))))
        goal = (max(1,min(39,round(target[0]/grid))),max(1,min(39,round(target[1]/grid))))
        heap = [(0,start)]
        previous = {start:None}
        costs = {start:0}
        directions = [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]
        while heap:
            _,node = heapq.heappop(heap)
            if node == goal:
                break
            for dx,dy in directions:
                nxt = node[0]+dx,node[1]+dy
                if not (1 <= nxt[0] <= 39 and 1 <= nxt[1] <= 39):
                    continue
                if nxt != goal and self.blocked(nxt[0]*grid,nxt[1]*grid,obstacles):
                    continue
                cost = costs[node]+math.hypot(dx,dy)
                if cost < costs.get(nxt,float("inf")):
                    costs[nxt] = cost
                    heapq.heappush(heap,(cost+math.hypot(goal[0]-nxt[0],goal[1]-nxt[1]),nxt))
                    previous[nxt] = node
        if goal not in previous:
            return [target]
        path = []
        node = goal
        while node is not None:
            path.append([node[0]*grid,node[1]*grid])
            node = previous[node]
        path.reverse()
        return path[1:]+[list(target)]

    def navigation_target(self,target):
        task = self.current_task
        key = task["id"],task.get("waypoint_index",0),len(self.known_obstacles)
        if key != self.navigation_key or not self.navigation_path:
            self.navigation_key = key
            self.navigation_path = self.local_path(target)
        while self.navigation_path and math.hypot(self.agent["x"]-self.navigation_path[0][0],
                self.agent["y"]-self.navigation_path[0][1]) < 13:
            self.navigation_path.pop(0)
        return self.navigation_path[0] if self.navigation_path else target

    def run(self):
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
                sense = self.mcp.tool("scene_sense",{"agent_id":self.agent_id})
                tick = sense["tick"]
                if tick == self.tick:
                    time.sleep(.004)
                    continue
                self.tick = tick
                self.partition = self.env.request("GET",self.env_port,"/partition")["blocked"]
                self.agent = sense["agent"]
                for obj in sense["objects"]:
                    self.known_objects[obj["id"]] = obj
                for obstacle in sense["obstacles"]:
                    self.known_obstacles[obstacle["id"]] = obstacle
                try:
                    self.mcp.tool("forecast_observe",{"tick":self.tick,"agent":self.agent,
                        "objects":list(self.known_objects.values()),"obstacles":list(self.known_obstacles.values())})
                    if self.agent.get("last_distance",0) > 0:
                        self.mcp.tool("forecast_feedback",{"tick":self.tick,"agent_id":self.agent_id,
                            "kind":self.agent["kind"],"distance":self.agent["last_distance"],"duration":1})
                except Exception:
                    pass
                self.flush_evidence()
                if self.agent["active"] and self.current_task and not self.pending_evidence:
                    self.execute_current()
                self.publish_status()
                self.processed_tick = self.tick
            except Exception as exc:
                self.log.write(event="loop_error",tick=self.tick,error=str(exc))
                time.sleep(.02)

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
        if not result.get("complete"):
            return
        if task.get("waypoints") and task["waypoint_index"]+1 < len(task["waypoints"]):
            task["waypoint_index"] += 1
            self.mcp.tool("scene_register_task",{"task":task})
            return
        evidence = {"evidence_id":f"E-{task['id']}-{self.agent_id}","task_id":task["id"],"agent_id":self.agent_id,
                    "action":task["action"],"object_id":task.get("object_id"),"completed_tick":self.tick,
                    "version":task["version"]}
        self.pending_evidence.append(evidence)
        self.completed_tasks.add(task["id"])
        self.current_task = None
        artifact = {"artifactId":f"artifact-{task['id']}","name":"环境完成证据",
                    "parts":[{"data":evidence,"mediaType":"application/json"}]}
        self.a2a_tasks[task["id"]]["status"] = {"state":"TASK_STATE_COMPLETED"}
        self.a2a_tasks[task["id"]]["artifacts"] = [artifact]
        self.log.write(event="environment_completion_evidence",tick=self.tick,**evidence)

    def flush_evidence(self):
        while self.pending_evidence:
            evidence = self.pending_evidence[0]
            try:
                response = self.orch.request("POST",self.orchestrator_port,"/evidence",evidence)
                if response.get("accepted"):
                    self.pending_evidence.pop(0)
                    self.log.write(event="evidence_acknowledged",tick=self.tick,evidence_id=evidence["evidence_id"])
                else:
                    return
            except Exception:
                return

    def publish_status(self):
        try:
            self.orch.request("POST",self.orchestrator_port,"/status",{"tick":self.tick,"agent":self.agent,
                "current_task":self.current_task["id"] if self.current_task else None,
                "status":self.agent.get("last_action","idle"),"known_objects":list(self.known_objects.values()),
                "known_obstacles":list(self.known_obstacles.values()),"pending_evidence":len(self.pending_evidence)})
        except Exception:
            pass


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--agent-id",required=True)
    parser.add_argument("--port",type=int,required=True)
    parser.add_argument("--env-port",type=int,required=True)
    parser.add_argument("--mcp-port",type=int,required=True)
    parser.add_argument("--orchestrator-port",type=int,required=True)
    parser.add_argument("--log-dir",required=True)
    args = parser.parse_args()
    app = A2AExecutorAgent(args.agent_id,args.port,args.env_port,args.mcp_port,args.orchestrator_port,args.log_dir)
    app.run()
