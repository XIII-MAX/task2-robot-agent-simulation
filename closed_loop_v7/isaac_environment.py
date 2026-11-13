"""HTTP environment backed by Isaac Sim, compatible with the handoff MCP/agent protocol.

The environment runs a single Isaac Sim main loop. HTTP requests from the agent processes are
marshalled onto that main thread via a small executor, because Isaac Sim APIs must not be
called concurrently from the HTTP server threads.
"""
from __future__ import annotations

import argparse
import json
import math
import queue
import threading
import time
import traceback
from pathlib import Path

from closed_loop_v2.common import JsonlLog, start_http_server, write_json
from closed_loop_v4.environment import GenericEnvironment
from closed_loop_v5.environment import NeighborEnvironment
from closed_loop_v5.scenarios import load_scenario

from .isaac_adapter import IsaacAdapter


class MainThreadExecutor:
    def __init__(self):
        self._queue = queue.Queue()
        self._stop = False

    def submit(self, fn):
        event = threading.Event()
        box = {}
        self._queue.put((fn, event, box))
        event.wait()
        if "exc" in box:
            raise box["exc"]
        return box.get("result")

    def process(self) -> None:
        while True:
            try:
                fn, event, box = self._queue.get(timeout=0.01)
            except queue.Empty:
                return
            try:
                box["result"] = fn()
            except Exception as exc:
                box["exc"] = exc
                traceback.print_exc()
            finally:
                event.set()

    def stop(self) -> None:
        self._stop = True


class ExecutorProxy:
    def __init__(self, env, executor: MainThreadExecutor):
        self.env = env
        self.executor = executor
        self.log = env.log

    def handle(self, method: str, path: str, payload):
        return self.executor.submit(lambda: self.env.handle(method, path, payload))


class IsaacEnvironment(NeighborEnvironment):
    def __init__(self, port: int, seed: int, scenario_name: str, condition: str, log_dir: str,
                 adapter: IsaacAdapter):
        config = load_scenario(scenario_name)
        self.adapter = adapter
        self.closed = False
        GenericEnvironment.__init__(self, port, seed, scenario_name, condition, log_dir,
                                    scenario_config=config)
        self.scenario = config
        self.frame_dir = Path(log_dir) / "isaac_frames"
        self.frame_dir.mkdir(parents=True, exist_ok=True)
        self.sync_agents()
        self.resolved_scenario = Path(log_dir) / "resolved_scenario.json"
        write_json(self.resolved_scenario, config)
        write_json(Path(log_dir) / "simulation_manifest.json", adapter.simulation_manifest())
        self.log.write(event="isaac_environment_initialized", tick=0,
                       agents=sorted(self.agents), objects=list(self.objects))

    # ------------------------------------------------------------------
    # position / sensing / movement
    # ------------------------------------------------------------------
    def sync_agents(self) -> None:
        for agent_id, agent in self.agents.items():
            x, y = self.adapter.position(agent_id)
            agent["x"], agent["y"] = float(x), float(y)

    def sense(self, agent_id: str) -> dict:
        self.sync_agents()
        result = NeighborEnvironment.sense(self, agent_id)
        agent = self.agents[agent_id]
        radius = self.scenario.get("sensor_radius", {}).get(agent["kind"], result["sense_radius"])
        result["objects"] = [
            obj for obj in result["objects"]
            if math.hypot(agent["x"] - obj["x"], agent["y"] - obj["y"]) <= radius
            and self.adapter.visible(agent_id, obj["id"])
        ]
        result["sense_radius"] = radius
        result["sensor_mode"] = "isaac_local_range"
        result["sensor_backend"] = "isaac_sim"
        return result

    def move(self, payload: dict) -> dict:
        agent = self.agents[payload["agent_id"]]
        if not agent["active"]:
            return {"ok": False, "reason": "agent_inactive", "agent": self.public_agent(agent)}
        before = (agent["x"], agent["y"])
        self.adapter.move(agent["id"], payload["target"])
        self.sync_agents()
        agent["last_distance"] = math.hypot(agent["x"] - before[0], agent["y"] - before[1])
        agent["last_action"] = "move"
        agent["energy"] = max(0.0, agent["energy"] - agent["last_distance"] * (0.006 if agent["kind"] == "ground" else 0.009))
        return {"ok": True, "agent": self.public_agent(agent),
                "arrived": math.hypot(agent["x"] - payload["target"][0], agent["y"] - payload["target"][1]) <= 14,
                "control_backend": "isaac_kinematic_placeholder"}

    def execute(self, payload: dict) -> dict:
        self.sync_agents()
        result = GenericEnvironment.execute(self, payload)
        result["execution_backend"] = "isaac_sim"
        result["simulation_tick"] = self.tick
        return result

    # ------------------------------------------------------------------
    # tick / HTTP API
    # ------------------------------------------------------------------
    def step(self) -> dict:
        result = GenericEnvironment.handle(self, "POST", "/step", {})
        self.adapter.tick()
        self.sync_agents()
        self.log.write(event="isaac_step", tick=self.tick, agents={
            agent_id: [round(agent["x"], 3), round(agent["y"], 3)]
            for agent_id, agent in self.agents.items()
        })
        return result

    def handle(self, method: str, path: str, payload):
        if path == "/step" and method == "POST":
            return 200, self.step()
        if path == "/capture" and method == "POST":
            return 200, self.adapter.capture(payload["agent_id"])
        if path == "/capture_overview" and method == "POST":
            return 200, self.adapter.capture_overview()
        if path == "/resolved_scenario":
            return 200, {"path": str(self.resolved_scenario)}
        if path == "/snapshot":
            self.sync_agents()
            return 200, GenericEnvironment.snapshot(self)
        if path == "/close" and method == "POST":
            if not self.closed:
                self.closed = True
                self.log.write(event="isaac_environment_closed", tick=self.tick)
            return 200, {"closed": True}
        if path == "/reset_episode" and method == "POST":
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
            self.sync_agents()
            self.log.write(event="episode_reset", tick=self.tick)
            return 200, {"reset": True, "tick": self.tick}
        return GenericEnvironment.handle(self, method, path, payload)


def run(port: int, seed: int, scenario_name: str, condition: str, log_dir: str) -> None:
    config = load_scenario(scenario_name)
    adapter = IsaacAdapter(config, log_dir)
    env = IsaacEnvironment(port, seed, scenario_name, condition, log_dir, adapter)
    executor = MainThreadExecutor()
    proxy = ExecutorProxy(env, executor)
    server = start_http_server(port, proxy)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"[isaac_environment] listening on {port}", flush=True)
    try:
        while not env.closed:
            executor.process()
            time.sleep(0.002)
        time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            server.shutdown()
        except Exception:
            pass
        try:
            adapter.close()
        except Exception:
            pass
        print("[isaac_environment] stopped", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--condition", default="nominal")
    parser.add_argument("--log-dir", required=True)
    parser.add_argument("--backend", default="isaac")
    args = parser.parse_args()
    run(args.port, args.seed, args.scenario, args.condition, args.log_dir)