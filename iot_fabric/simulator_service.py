import argparse
import json
import os
from pathlib import Path
import socket
import subprocess
import time

ROOT = Path("/home/dataset-assist-0/world-model-orchestration")
RUNTIME = ROOT / "results/iot_fabric/runtime"
RUNTIME.mkdir(parents=True, exist_ok=True)


def status():
    pid_path = RUNTIME / "simulator.pid"
    pid = int(pid_path.read_text()) if pid_path.exists() else None
    alive = pid and Path(f"/proc/{pid}").exists()
    with socket.socket() as sock:
        sock.settimeout(.5)
        port_open = sock.connect_ex(("127.0.0.1", 2000)) == 0
    return {"pid": pid, "alive": bool(alive), "rpc_port_open": port_open}


def start(map_name):
    current = status()
    if current["alive"] and current["rpc_port_open"]:
        return current
    roots = [Path("/tmp/world-sim-cache/carla0915_rootfs/home/carla"),
             Path("/tmp/world-sim-cache/carla0915_rootfs/CARLA_0.9.15")]
    root = next((p for p in roots if (p / "CarlaUE4.sh").exists()), None)
    if root is None:
        matches = list(Path("/tmp/world-sim-cache/carla0915_rootfs").glob("**/CarlaUE4.sh"))
        if not matches:
            raise RuntimeError("city simulator is not installed")
        root = matches[0].parent
    env = dict(os.environ)
    env.update(DISPLAY=":1", HOME="/tmp/world-sim-cache/home", CITY_SIM_ROOT=str(root), CITY_AERIAL_MODE="kinematic",
               NVIDIA_DRIVER_CAPABILITIES="all")
    nvidia_vk = Path("/tmp/world-sim-cache/carla0915_rootfs/usr/share/vulkan/icd.d/nvidia_icd.json")
    if nvidia_vk.exists():
        env["VK_ICD_FILENAMES"] = str(nvidia_vk)
    nvidia_egl = Path("/usr/share/glvnd/egl_vendor.d/10_nvidia.json")
    if nvidia_egl.exists():
        env["__EGL_VENDOR_LIBRARY_FILENAMES"] = str(nvidia_egl)
    driver = Path("/tmp/world-sim-cache/nvidia535-driver")
    if driver.exists():
        env["LD_LIBRARY_PATH"] = str(driver) + ":" + env.get("LD_LIBRARY_PATH", "")
        env["VK_ICD_FILENAMES"] = str(driver / "nvidia_icd.json")
        env["__EGL_VENDOR_LIBRARY_FILENAMES"] = str(driver / "10_nvidia.json")
    log = (RUNTIME / "simulator.log").open("w")
    command = [str(root / "CarlaUE4.sh"), map_name, "-RenderOffScreen", "-vulkan", "-nosound",
               "-quality-level=High", "-world-port=2000", "-ResX=960", "-ResY=540"]
    process = subprocess.Popen(command, cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT,
                               start_new_session=True)
    (RUNTIME / "simulator.pid").write_text(str(process.pid))
    (RUNTIME / "launch.json").write_text(json.dumps({"command": command, "root": str(root), "pid": process.pid,
        "aerial_mode": "kinematic_camera_no_rotor_dynamics"}, indent=2))
    return {"pid": process.pid, "root": str(root), "command": command}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["start", "status"])
    parser.add_argument("--map", default="Town10HD_Opt")
    args = parser.parse_args()
    print(json.dumps(status() if args.action == "status" else start(args.map), ensure_ascii=False, indent=2))
