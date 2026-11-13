import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

from closed_loop_v2.common import write_json

ROOT = Path(__file__).resolve().parents[1]


def main(run_dir, web_port):
    run = Path(run_dir).resolve()
    manifest = json.loads((run / "process_manifest.json").read_text())
    agents = json.loads((run / "final_agents.json").read_text())
    agent_ports = dict(zip(agents, manifest["ports"][4:]))
    config = {"run_dir": str(run), "env_port": manifest["env_port"], "search_port": manifest["search_port"],
              "coordinator_port": manifest["coordinator_port"], "agent_ports": agent_ports}
    config_path = run / "live_config.json"
    write_json(config_path, config)
    processes = {}
    for name, module, args in [("driver", "iot_fabric.live_driver", ["--config", str(config_path)]),
                               ("web", "iot_fabric.web_service", ["--config", str(config_path), "--port", str(web_port)]),
                               ("director", "iot_fabric.director", ["--config", str(config_path)])]:
        log = (run / f"online_{name}.log").open("a")
        executable = "/tmp/world-sim-cache/python37/bin/python" if name == "director" else sys.executable
        process = subprocess.Popen([executable, "-u", "-m", module, *args], cwd=ROOT,
            env=dict(os.environ, PYTHONPATH=str(ROOT)), stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes[name] = process.pid
    write_json(run / "online_services.json", {"processes": processes, "web_port": web_port,
        "url": f"http://127.0.0.1:{web_port}", "config": str(config_path)})
    print(json.dumps(processes, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run_dir")
    parser.add_argument("--web-port", type=int, default=18600)
    args = parser.parse_args()
    main(args.run_dir, args.web_port)
