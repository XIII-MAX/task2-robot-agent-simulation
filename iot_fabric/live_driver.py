import argparse
import json
import time
from pathlib import Path

from closed_loop_v2.common import JsonlLog, NetworkClient, write_json
from closed_loop_v6.run_iot import wait_ticks


def run(config_path):
    config = json.loads(Path(config_path).read_text())
    run_dir = Path(config["run_dir"])
    client = NetworkClient("live-driver", run_dir / "live_driver_transport.jsonl")
    snapshots = JsonlLog(run_dir / "live_snapshots.jsonl")
    errors = JsonlLog(run_dir / "live_driver_errors.jsonl")
    while True:
        try:
            client.request("POST", config["env_port"], "/step", {}, timeout=30)
            environment = client.request("GET", config["env_port"], "/snapshot")
            tick = environment["tick"]
            wait_ticks(client, list(config["agent_ports"].values()), tick, 120)
            if tick % 3 == 0:
                state = client.request("GET", config["coordinator_port"], "/state")
                environment = client.request("GET", config["env_port"], "/snapshot")
                agents = {a: client.request("GET", p, "/state") for a, p in config["agent_ports"].items()}
                snapshots.write(environment=environment, agents=agents)
            state = client.request("GET", config["coordinator_port"], "/state")
            write_json(run_dir / "live_status.json", {"tick": tick, "heartbeat": time.time(),
                "tasks": state["task_records"], "mission": state["mission"]})
            time.sleep(.03)
        except Exception as exc:
            errors.write(error=str(exc), time=time.time())
            time.sleep(.2)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    args = parser.parse_args()
    run(args.config)
