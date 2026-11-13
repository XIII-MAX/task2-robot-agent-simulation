import argparse
import io
import json
from pathlib import Path
import sys
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "external/python_deps"))
from closed_loop_v2.common import NetworkClient
from iot_fabric.overview import render_overview


class WebService:
    def __init__(self, config_path):
        self.config = json.loads(Path(config_path).read_text())
        self.root = Path(self.config["run_dir"]).resolve()
        self.manifest = json.loads((self.root / "simulation_manifest.json").read_text())
        self.client = NetworkClient("web", self.root / "web_transport.jsonl")
        self.static = Path(__file__).parent / "static/index.html"

    def agent_states(self):
        return {agent_id: self.client.request("GET", port, "/state") for agent_id, port in self.config["agent_ports"].items()}

    def request(self, path, payload=None):
        if path == "/api/state":
            registry = self.client.request("GET", self.config["search_port"], "/registry")
            environment = self.client.request("GET", self.config["env_port"], "/snapshot")
            global_state = self.client.request("GET", self.config["coordinator_port"], "/state")
            return {"registry": registry["devices"], "tasks": global_state["task_records"],
                    "tick": environment["tick"], "mode": "live_simulation", "coordinator": global_state["global_leader"],
                    "mission": global_state["mission"]}
        if path == "/api/agents":
            states = self.agent_states()
            teams = {}
            for agent_id, state in states.items():
                leader = state.get("team_leader") or agent_id
                team = teams.setdefault(leader, {"leader": leader, "members": []})
                team["members"].append(agent_id)
            return {"agents": states, "teams": teams,
                    "coordinator": self.client.request("GET", self.config["coordinator_port"], "/state")["global_leader"]}
        if path == "/api/events":
            return {"events": self.events()}
        if path == "/api/query":
            return self.client.request("POST", self.config["search_port"], "/queries", payload, timeout=700)
        if path == "/api/task":
            return self.client.request("POST", self.config["search_port"], "/tasks", payload, timeout=700)
        raise ValueError("unsupported API")

    def tail(self, path, count=120):
        if not path.exists():
            return []
        with path.open("rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size-180000))
            lines = f.read().decode(errors="ignore").splitlines()
        events = []
        for line in lines[-count:]:
            try:
                events.append(json.loads(line))
            except json.JSONDecodeError:
                pass
        return events

    def events(self):
        selected = []
        paths = list(self.root.glob("[GU][0-9].jsonl")) + [self.root / "environment.jsonl", self.root / "search_agent.jsonl"]
        interesting = {"emergent_team_leader", "emergent_region_leader", "emergent_global_leader", "mission_synchronized",
            "global_goal_understood", "global_object_task_created", "layer_plan_selected", "team_task_dispatched",
            "local_task_accepted", "environment_completion_evidence", "federated_query_started", "local_observation_ingested",
            "global_completion_evidence", "late_offer_response_ignored", "communication_recovery_move", "environment_changed",
            "stale_global_allocation_discarded", "agent_episode_reset", "global_region_rejected_reallocate"}
        for path in paths:
            for event in self.tail(path):
                if event.get("event") not in interesting:
                    continue
                text, protocol = self.describe(event)
                kind = event["event"]
                selected.append({"tick": event.get("tick"), "wall_time": event.get("wall_time", 0),
                    "agent": event.get("agent_id") or event.get("owner") or path.stem,
                    "protocol": protocol, "text": text, "kind": kind})
        selected.sort(key=lambda e: e["wall_time"], reverse=True)
        return selected[:24]

    def describe(self, e):
        kind = e["event"]
        agent = e.get("agent_id") or e.get("owner") or "系统"
        task = e.get("task_id") or e.get("object_id") or ""
        descriptions = {
            "emergent_team_leader": (f"{agent} 经邻居互联成为小队负责人", "自组织"),
            "emergent_region_leader": (f"{agent} 经小队负责人选举成为区域负责人", "自组织"),
            "emergent_global_leader": (f"{agent} 经区域负责人选举成为总协调", "自组织"),
            "mission_synchronized": (f"{agent} 接收并确认联合任务及指挥链", "A2A"),
            "global_goal_understood": ("总协调解析自然语言目标并生成任务依赖", "任务理解"),
            "global_object_task_created": (f"根据局部发现创建后续任务 {task}", "任务编排"),
            "layer_plan_selected": (f"{agent} 完成候选方案预演并选择 {e.get('selected', '')}", "世界模型"),
            "team_task_dispatched": (f"{agent} 向小队成员派发 {task}", "A2A"),
            "local_task_accepted": (f"{agent} 接受任务 {task}", "A2A"),
            "environment_completion_evidence": (f"{agent} 完成任务 {task} 并生成环境证据", "执行反馈"),
            "federated_query_started": ("搜索协调 Agent 向各设备分发实时查询", "A2A"),
            "local_observation_ingested": (f"{agent} 回传局部观测、位置及设备状态", "查询反馈"),
            "global_completion_evidence": (f"总协调确认任务完成证据 {task}", "结果汇聚"),
            "late_offer_response_ignored": (f"{agent} 忽略已完成分配的迟到回包 {task}", "可靠性"),
            "communication_recovery_move": (f"{agent} 移动恢复通信连接并补传结果", "通信恢复"),
            "environment_changed": ("环境状态发生变化，触发局部重编排", "环境反馈"),
            "stale_global_allocation_discarded": (f"丢弃过期任务分配 {task}", "一致性"),
            "agent_episode_reset": (f"{agent} 完成一轮任务并恢复初始位姿", "新一轮演练"),
            "global_region_rejected_reallocate": (f"区域无法承担 {task}，退回总协调重新分配", "重编排"),
        }
        text, protocol = descriptions.get(kind, (kind, "协议"))
        if kind == "layer_plan_selected":
            text = f"{agent} 完成候选方案预演并选择 {e.get('selected', e.get('selected_candidate_id', ''))}"
        return text, protocol

    def snapshots(self, count=14):
        path = self.root / "live_snapshots.jsonl"
        if not path.exists():
            return []
        with path.open("rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size-1400000))
            lines = f.read().decode(errors="ignore").splitlines()
        result = []
        for line in lines[-count:]:
            try:
                result.append(json.loads(line))
            except json.JSONDecodeError:
                pass
        return result

    def png(self, image):
        data = io.BytesIO()
        image.save(data, format="PNG")
        return data.getvalue()

    def image(self, path):
        if path.startswith("/api/overview"):
            snapshots = self.snapshots()
            if not snapshots:
                raise ValueError("no live snapshot")
            tick = snapshots[-1]["environment"]["tick"]
            frames = list((self.root / "frames").glob("city_*.png"))
            frame = min(frames, key=lambda p: abs(int(p.stem.split("_")[-1])-tick))
            return self.png(render_overview(self.manifest, snapshots, frame))
        if path.startswith("/api/fpv"):
            kind = urllib.parse.parse_qs(urllib.parse.urlsplit(path).query).get("kind", ["air"])[0]
            directory = self.root / ("air_frames" if kind == "air" else "ground_frames")
            frames = sorted(directory.glob("*.png"))
            if not frames:
                raise ValueError("no first person frame")
            return frames[-1].read_bytes()
        query = urllib.parse.parse_qs(urllib.parse.urlsplit(path).query)
        target = Path(query["path"][0]).resolve()
        assert target.suffix.lower() == ".png" and self.root in target.parents
        return target.read_bytes()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--port", type=int, default=18600)
    args = parser.parse_args()
    service = WebService(args.config)
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            try:
                if self.path == "/":
                    data, content = service.static.read_bytes(), "text/html; charset=utf-8"
                elif self.path.startswith(("/api/overview", "/api/fpv", "/api/evidence")):
                    data, content = service.image(self.path), "image/png"
                else:
                    data, content = json.dumps(service.request(self.path), ensure_ascii=False).encode(), "application/json; charset=utf-8"
                self.send_response(200)
            except Exception as exc:
                data, content = json.dumps({"error": str(exc)}, ensure_ascii=False).encode(), "application/json"
                self.send_response(500)
            self.send_header("Content-Type", content)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
        def do_POST(self):
            try:
                payload = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
                data = json.dumps(service.request(self.path, payload), ensure_ascii=False).encode()
                self.send_response(200)
            except Exception as exc:
                data = json.dumps({"error": str(exc)}, ensure_ascii=False).encode()
                self.send_response(500)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        def log_message(self, *args):
            return
    ThreadingHTTPServer(("0.0.0.0", args.port), Handler).serve_forever()
