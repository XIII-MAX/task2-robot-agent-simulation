import argparse
import os
import queue
import threading
import time

from closed_loop_v2.common import NetworkClient
from closed_loop_v5.agent import DistributedDeviceAgent


class SearchEnabledDeviceAgent(DistributedDeviceAgent):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.search_port = int(os.environ["IOT_SEARCH_PORT"])
        self.search_outbox = queue.Queue()
        threading.Thread(target=self.flush_search_observations, daemon=True).start()
        self.search_client = NetworkClient(self.agent_id, f"{args[5]}/iot_transport_{self.agent_id}.jsonl")

    def handle(self, method, path, payload):
        if path == "/mission" and method == "POST" and self.global_leader == self.agent_id and self.mission:
            with self.lock:
                if any(task["status"] != "completed" for task in self.task_records.values()):
                    return 409, {"accepted": False, "reason": "mission_in_progress"}
                self.mcp.tool("scene_reset_episode", {})
                self.route("episode_reset", {}, "all")
        if path == "/search" and method == "POST":
            with self.lock:
                if self.global_leader != self.agent_id:
                    return 409, {"accepted": False, "reason": "not_emergent_global_leader"}
                expected = {member["id"] for region in self.region_summaries.values()
                            for team in region["teams"].values() for member in team["members"] if member.get("active")}
                expected.add(self.agent_id)
                query = dict(payload["spec"], coordinator_id=self.agent_id)
                self.route("iot_query", query, "all")
                self.log.write(event="federated_query_distributed", tick=self.tick,
                               query_id=payload["spec"]["query_id"], expected_devices=sorted(expected))
                return 200, {"accepted": True, "expected_devices": sorted(expected)}
        return super().handle(method, path, payload)

    def receive_kind(self, kind, payload, envelope):
        if kind == "episode_reset":
            self.current_task = None
            self.mission = None
            for name in ["completed_tasks", "known_objects", "global_known_objects", "global_evidence", "task_records",
                         "a2a_tasks", "pending_tasks", "offer_responses", "pending_offer_members", "offer_response_outbox",
                         "commit_outbox", "evidence_outbox", "object_outbox", "region_task_ids", "region_allocations",
                         "region_task_records", "region_pending_allocations"]:
                getattr(self, name).clear()
            self.navigation_key, self.navigation_path = None, []
            self.log.write(event="agent_episode_reset", tick=self.tick)
            return {"reset": True}
        if kind == "iot_query":
            self.log.write(event="iot_query_received", tick=self.tick, query_id=payload["query_id"], source=envelope["source"], route=envelope["route"])
            sense = self.mcp.tool("scene_sense", {"agent_id": self.agent_id})
            observation = {"schema": "iot-local-observation-v1", "query_id": payload["query_id"],
                           "agent_id": self.agent_id, "kind": self.agent["kind"], "active": self.agent["active"],
                           "capabilities": self.agent["capabilities"], "position": [self.agent["x"], self.agent["y"]],
                           "energy": self.agent["energy"], "neighbors": sorted(self.neighbors),
                           "tick": sense["tick"], "sense_radius": sense["sense_radius"],
                           "sensor_mode": "simulator_local_range",
                           "objects": [{k: v for k, v in obj.items() if k != "completed"} for obj in sense["objects"]]}
            if sense["objects"] and (payload.get("object_label") or payload.get("object_id")):
                try:
                    observation["camera_evidence"] = self.mcp.tool("scene_capture", {"agent_id": self.agent_id})
                except Exception as exc:
                    observation["camera_error"] = str(exc)
            if self.global_leader == self.agent_id:
                self.forward_observation(observation)
            elif payload.get("coordinator_id") or self.global_leader:
                self.route("iot_observation", observation, payload.get("coordinator_id", self.global_leader))
            self.log.write(event="iot_observation_originated", tick=self.tick, query_id=payload["query_id"])
            return {"observed": True}
        if kind == "iot_observation" and self.global_leader == self.agent_id:
            self.forward_observation(payload)
            return {"forwarded": True}
        return super().receive_kind(kind, payload, envelope)

    def forward_observation(self, observation):
        self.search_outbox.put(observation)

    def flush_search_observations(self):
        while True:
            observation = self.search_outbox.get()
            self.send_observation(observation)

    def send_observation(self, observation):
        try:
            self.search_client.request("POST", self.search_port, "/observations", {"observation": observation}, timeout=10)
            self.log.write(event="local_observation_returned", tick=self.tick,
                           query_id=observation["query_id"], source=observation["agent_id"])
        except Exception as exc:
            self.log.write(event="observation_return_failed", tick=self.tick, error=str(exc),
                           query_id=observation["query_id"], source=observation["agent_id"])


if __name__ == "__main__":
    from closed_loop_v2.common import read_json
    parser = argparse.ArgumentParser()
    parser.add_argument("--agent-id", required=True)
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--env-port", type=int, required=True)
    parser.add_argument("--mcp-port", type=int, required=True)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--log-dir", required=True)
    parser.add_argument("--policy-file")
    args = parser.parse_args()
    policy = read_json(args.policy_file) if args.policy_file else None
    app = SearchEnabledDeviceAgent(args.agent_id, args.port, args.env_port, args.mcp_port,
                                   args.scenario, args.log_dir, policy)
    app.run()
