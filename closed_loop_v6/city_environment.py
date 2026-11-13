import argparse
import copy
from pathlib import Path

from closed_loop_v2.common import start_http_server, write_json
from closed_loop_v4.environment import GenericEnvironment
from closed_loop_v5.scenarios import load_scenario
from closed_loop_v5.environment import NeighborEnvironment
from closed_loop_v6.city_adapter import CityAdapter


class CityEnvironment(NeighborEnvironment):
    def __init__(self, port, seed, scenario_name, condition, log_dir):
        config = load_scenario(scenario_name)
        self.adapter = CityAdapter(copy.deepcopy(config), log_dir)
        config = self.adapter.scenario
        GenericEnvironment.__init__(self, port, seed, scenario_name, condition, log_dir, scenario_config=config)
        self.scenario = config
        self.last_distances = {}
        self.closed = False
        self.resolved_path = Path(log_dir) / "resolved_scenario.json"
        write_json(self.resolved_path, config)
        write_json(Path(log_dir) / "simulation_manifest.json", self.adapter.log)
        self.sync_agents()

    def sync_agents(self):
        for agent_id, agent in self.agents.items():
            agent["x"], agent["y"] = self.adapter.position(agent_id)
            agent["last_distance"] = self.last_distances.get(agent_id, 0)

    def sense(self, agent_id):
        self.sync_agents()
        return super().sense(agent_id)

    def sense(self, agent_id):
        result = super().sense(agent_id)
        agent = self.agents[agent_id]
        radius = self.scenario.get("sensor_radius", {}).get(agent["kind"], result["sense_radius"])
        import math
        result["objects"] = [obj for obj in result["objects"] if math.hypot(agent["x"]-obj["x"], agent["y"]-obj["y"]) <= radius and self.adapter.visible(agent_id, obj["id"])]
        result["sense_radius"] = radius
        return result

    def move(self, payload):
        agent = self.agents[payload["agent_id"]]
        if not agent["active"]:
            return {"ok": False, "reason": "agent_inactive", "agent": self.public_agent(agent)}
        self.adapter.move(agent["id"], payload["target"])
        self.sync_agents()
        agent["last_action"] = "move"
        agent["energy"] = max(0, agent["energy"] - agent["last_distance"] * (.006 if agent["kind"] == "ground" else .009))
        return {"ok": True, "agent": self.public_agent(agent),
                "arrived": ((agent["x"] - payload["target"][0]) ** 2 + (agent["y"] - payload["target"][1]) ** 2) ** .5 <= 14,
                "control_backend": "road_vehicle" if agent["kind"] == "ground" else "native_multirotor" if self.adapter.aerial_mode == "native" else "kinematic_camera"}

    def execute(self, payload):
        self.sync_agents()
        result = super().execute(payload)
        result["execution_backend"] = "city_simulator"
        result["simulation_tick"] = self.tick
        return result

    def step(self):
        result = super().handle("POST", "/step", {})
        self.last_distances = self.adapter.tick()
        if self.tick % 3 == 0:
            self.adapter.save_overview(self.tick)
        self.sync_agents()
        return result

    def handle(self, method, path, payload):
        if path == "/step" and method == "POST":
            with self.lock:
                return 200, self.step()
        if path == "/resolved_scenario":
            return 200, {"path": str(self.resolved_path)}
        if path == "/capture" and method == "POST":
            with self.lock:
                return 200, {"agent_id": payload["agent_id"], "tick": self.tick,
                             "image_path": self.adapter.capture(payload["agent_id"]), "evidence_type": "rendered_sensor_rgb",
                             "frame": self.adapter.world.get_snapshot().frame, "motion_model": self.adapter.aerial_mode}
        if path == "/capture_overview" and method == "POST":
            with self.lock:
                return 200, {"image_path": self.adapter.capture_overview(), "tick": self.tick}
        if path == "/reset_episode" and method == "POST":
            with self.lock:
                for obj in self.objects.values():
                    obj["completed"] = False
                    obj["completed_actions"] = []
                self.tasks = {}
                self.operations.clear()
                self.operation_owners.clear()
                self.operation_participants.clear()
                for agent in self.agents.values():
                    agent["last_action"] = "idle"
                self.adapter.reset_episode()
                self.last_distances = {}
                self.sync_agents()
                self.log.write(event="episode_reset", tick=self.tick)
                return 200, {"reset": True, "tick": self.tick}
        if path == "/close" and method == "POST":
            with self.lock:
                if not self.closed:
                    self.adapter.close()
                    self.closed = True
                return 200, {"closed": True}
        return super().handle(method, path, payload)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--condition", default="nominal")
    parser.add_argument("--log-dir", required=True)
    parser.add_argument("--backend", default="carla")
    args = parser.parse_args()
    start_http_server(args.port, CityEnvironment(args.port, args.seed, args.scenario,
                                                 args.condition, args.log_dir)).serve_forever()
