import argparse
import json
import os
import threading
import time
import urllib.request
import uuid

from closed_loop_v2.common import JsonlLog, NetworkClient, start_http_server, write_json
from closed_loop_v3.a2a import agent_card, message, task_record
from closed_loop_v5.llm import XingchenAgentModel
from iot_fabric.protocol import CAPABILITY_ALIASES, QUERY_SCHEMA, match_observation, validate_query


class SearchAgent:
    def __init__(self, port, coordinator_port, log_dir):
        self.port, self.coordinator_port = port, coordinator_port
        self.log = JsonlLog(f"{log_dir}/search_agent.jsonl")
        self.lock = threading.RLock()
        self.queries, self.tasks, self.registry = {}, {}, {}
        self.client = NetworkClient("search-agent", f"{log_dir}/search_transport.jsonl")
        self.llm = XingchenAgentModel("search-agent", self.log)

    def handle(self, method, path, payload):
        if path == "/queries" and method == "POST":
            return 200, self.search(payload.get("text"), payload.get("query"), payload.get("wait", True))
        if path == "/tasks" and method == "POST":
            return 200, self.dispatch(payload)
        if path == "/rpc" and method == "POST":
            return 200, self.rpc(payload)
        with self.lock:
            if path == "/health":
                return 200, {"ok": True, "queries": len(self.queries), "tasks": len(self.tasks)}
            if path == "/.well-known/agent-card.json":
                card = agent_card("search", self.port, ["capability_search", "local_observation_search", "task_dispatch"])
                card["name"] = "智联网搜索与调度Agent"
                return 200, card
            if path == "/registry":
                return 200, {"devices": sorted(self.registry.values(), key=lambda x: x["agent_id"])}
            if path == "/observations" and method == "POST":
                observation = payload["observation"]
                if observation.get("schema") != "iot-local-observation-v1":
                    return 422, {"error": "unsupported observation schema"}
                self.registry[observation["agent_id"]] = observation
                query = self.queries.get(observation["query_id"])
                if query:
                    candidate = dict(observation)
                    if match_observation(candidate, query["spec"]):
                        query["responses"][observation["agent_id"]] = candidate
                    query["received"].add(observation["agent_id"])
                    query["updated_at"] = time.time()
                self.log.write(event="local_observation_ingested", query_id=observation["query_id"],
                               agent_id=observation["agent_id"], tick=observation["tick"])
                return 200, {"accepted": True}
            if path == "/queries" and method == "POST":
                return 200, self.search(payload.get("text"), payload.get("query"), payload.get("wait", True))
            if path.startswith("/queries/"):
                query = self.queries.get(path.rsplit("/", 1)[-1])
                return (200, self.query_result(query)) if query else (404, {"error": "unknown query"})
            if path == "/tasks" and method == "POST":
                return 200, self.dispatch(payload)
            if path.startswith("/tasks/"):
                task = self.tasks.get(path.rsplit("/", 1)[-1])
                return (200, self.refresh_task(task)) if task else (404, {"error": "unknown task"})
            if path == "/rpc" and method == "POST":
                return 200, self.rpc(payload)
            return 404, {"error": "not_found"}

    def interpret(self, text):
        if not self.llm.api_key:
            raise RuntimeError("自然语言查询需要 XINGCHEN_API_KEY；也可以直接提交结构化 query")
        raw = self.llm.decide("search", "把用户查询翻译为结构化智联网查询，不得猜测设备或结果。只输出 capability、kind、object_id、object_label、near、radius、limit 中需要的字段。kind只能是ground或aerial；capability只能是search、verify或rescue。低空搜索、空中巡查对应search，复核对应verify，救援对应rescue；位置未知不要给near。",
            {"user_query": text, "schema": QUERY_SCHEMA})
        return validate_query(raw, "pending")

    def search(self, text, structured, wait):
        query_id = "Q-" + uuid.uuid4().hex[:12]
        parsed = self.interpret(text) if structured is None else structured
        parsed.pop("query_id", None)
        if parsed.get("capability"):
            parsed["capability"] = CAPABILITY_ALIASES.get(parsed["capability"], parsed["capability"])
        spec = validate_query(parsed, query_id)
        record = {"query_id": query_id, "text": text, "spec": spec, "created_at": time.time(),
                  "responses": {}, "received": set(), "expected": []}
        self.queries[query_id] = record
        result = self.client.request("POST", self.coordinator_port, "/search", {"spec": spec}, timeout=30)
        record["expected"] = set(result["expected_devices"])
        self.log.write(event="federated_query_started", query_id=query_id, spec=spec,
                       expected_devices=sorted(record["expected"]), interpretation_model=self.llm.model if text else "structured")
        if wait:
            self.wait(record, 90)
        return self.query_result(record)

    def wait(self, record, timeout):
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self.lock:
                if record["expected"] and record["expected"] <= record["received"]:
                    return
            time.sleep(.05)

    def query_result(self, record):
        complete = bool(record["expected"]) and record["expected"] <= record["received"]
        return {"query_id": record["query_id"], "schema": QUERY_SCHEMA, "spec": record["spec"],
                "status": "completed" if complete else "partial",
                "expected_devices": sorted(record["expected"]), "responding_devices": sorted(record["received"]),
                "result_count": len(record["responses"]),
                "results": sorted(record["responses"].values(), key=lambda x: x["agent_id"]),
                "age_ms": round((time.time() - record["updated_at"] if record.get("updated_at") else time.time() - record["created_at"]) * 1000, 2),
                "scope": "device_local_observations_not_global_ground_truth"}

    def dispatch(self, payload):
        if not isinstance(payload.get("goal"), str) or not payload["goal"].strip():
            raise ValueError("goal is required")
        task_id = "MISSION-" + uuid.uuid4().hex[:12]
        response = self.client.request("POST", self.coordinator_port, "/mission", {"text": payload["goal"]}, timeout=600)
        record = {"id": task_id, "goal": payload["goal"], "coordinator": response["global_leader"],
                  "status": "submitted", "mission": response["mission"], "created_at": time.time()}
        self.tasks[task_id] = record
        self.log.write(event="protocol_task_dispatched", task_id=task_id, coordinator=response["global_leader"])
        return record

    def refresh_task(self, record):
        state = self.client.request("GET", self.coordinator_port, "/state", timeout=10)
        records = state["task_records"]
        completed = sum(t["status"] == "completed" for t in records)
        record["task_records"] = records
        record["progress"] = {"completed": completed, "total": len(records)}
        record["status"] = "completed" if records and completed == len(records) else "working"
        record["environment_tick"] = state["tick"]
        return record

    def rpc(self, payload):
        try:
            method, params = payload["method"], payload.get("params", {})
            if method == "SendMessage":
                data = next(p["data"] for p in params["message"]["parts"] if "data" in p)
                if data.get("intent") == "search":
                    result = self.search(data.get("text"), data.get("query"), True)
                elif data.get("intent") == "dispatch":
                    result = self.dispatch(data)
                else:
                    raise ValueError("unsupported intent")
                return {"jsonrpc": "2.0", "id": payload.get("id"),
                        "result": {"message": message(data=result, role="ROLE_AGENT")}}
            if method == "GetTask":
                task_id = params["id"]
                if task_id not in self.tasks:
                    raise ValueError("TaskNotFoundError")
                record = self.refresh_task(self.tasks[task_id])
                protocol_task = task_record(task_id, "TASK_STATE_COMPLETED" if record["status"] == "completed" else "TASK_STATE_WORKING")
                protocol_task["progress"] = record["progress"]
                protocol_task["task_records"] = record["task_records"]
                return {"jsonrpc": "2.0", "id": payload.get("id"), "result": {"task": protocol_task}}
            raise ValueError("UnsupportedOperationError")
        except Exception as exc:
            self.log.write(event="a2a_error", error=str(exc))
            return {"jsonrpc": "2.0", "id": payload.get("id"), "error": {"code": -32602, "message": str(exc)}}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--coordinator-port", type=int, required=True)
    parser.add_argument("--log-dir", required=True)
    args = parser.parse_args()
    start_http_server(args.port, SearchAgent(args.port, args.coordinator_port, args.log_dir)).serve_forever()
