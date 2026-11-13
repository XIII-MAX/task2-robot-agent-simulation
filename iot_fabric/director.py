import argparse
import json
import math
import os
from pathlib import Path
import shutil
import signal
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, "/tmp/world-sim-cache/carla0915_rootfs/home/carla/PythonAPI/carla")
import carla


class Director:
    def __init__(self, config_path):
        self.config = json.loads(Path(config_path).read_text())
        self.run = Path(self.config["run_dir"])
        self.manifest = json.loads((self.run / "simulation_manifest.json").read_text())
        self.client = carla.Client("127.0.0.1", 2000)
        self.client.set_timeout(30)
        self.world = self.client.get_world()
        bp = self.world.get_blueprint_library().find("sensor.camera.rgb")
        bp.set_attribute("image_size_x", "1280")
        bp.set_attribute("image_size_y", "720")
        bp.set_attribute("fov", "75")
        center = self.manifest["coordinate_transform"]["center"]
        self.camera = self.world.spawn_actor(bp, carla.Transform(carla.Location(center[0], center[1], 100)))
        self.latest = None
        self.ground_camera = None
        self.ground_latest = None
        self.ground_frame = -1
        self.lock = threading.Lock()
        self.camera.listen(self.receive)
        self.running = True
        self.previous_frame = -1
        self.previous_snapshot = None
        self.heading = math.pi

    def receive(self, image):
        with self.lock:
            self.latest = image

    def world_xy(self, point, z=0):
        center = self.manifest["coordinate_transform"]["center"]
        scale = self.manifest["coordinate_transform"]["scale"]
        return carla.Location(center[0] + (point[0]-100)*scale,
                              center[1] + (point[1]-100)*scale, z)

    def focus(self, snapshot):
        candidates = [(a, s) for a, s in snapshot["agents"].items() if s.get("current_task")]
        ground = next(((a, s) for a, s in candidates if a.startswith("G")), None)
        agent_id, state = ground or (candidates[0] if candidates else ("G2", snapshot["agents"]["G2"]))
        task = state.get("current_task")
        agent = next(a for a in snapshot["environment"]["agents"] if a["id"] == agent_id)
        return agent_id, agent, task

    def update_camera(self, snapshot):
        agent_id, agent, task = self.focus(snapshot)
        point = [agent["x"], agent["y"]]
        if agent_id.startswith("G"):
            target = task["target"] if task else point
            dx, dy = target[0]-point[0], target[1]-point[1]
            if abs(dx)+abs(dy) > .2:
                self.heading = math.atan2(dy, dx)
            camera_loc = self.world_xy([point[0]-8*math.cos(self.heading), point[1]-8*math.sin(self.heading)], 4.5)
            rotation = carla.Rotation(pitch=-18, yaw=180)
        else:
            camera_loc = self.world_xy([point[0]-9, point[1]-9], 42)
            rotation = carla.Rotation(pitch=-16, yaw=45)
        self.camera.set_transform(carla.Transform(camera_loc, rotation))
        return agent_id, task

    def snapshot(self):
        path = self.run / "live_snapshots.jsonl"
        if not path.exists():
            return None
        try:
            with path.open("rb") as f:
                f.seek(0, 2)
                size = f.tell()
                f.seek(max(0, size-1000000))
                lines = f.read().decode().splitlines()
            return json.loads(lines[-1]) if lines else None
        except (OSError, json.JSONDecodeError):
            return None

    def air_capture(self, tick):
        from closed_loop_v2.common import NetworkClient
        client = NetworkClient("air-director", self.run / "air_director_transport.jsonl")
        agent_id = "U1" if tick % 12 else "U2"
        result = client.request("POST", self.config["env_port"], "/capture", {"agent_id": agent_id}, timeout=30)
        source = Path(result["image_path"])
        target = self.run / "air_frames" / f"air_{tick:04d}.png"
        target.parent.mkdir(exist_ok=True)
        shutil.copy2(source, target)

    def ground_capture(self, tick):
        snapshot = self.previous_snapshot
        agent = next(a for a in snapshot["environment"]["agents"] if a["id"] == "G2")
        loc = self.world_xy([agent["x"]-3, agent["y"]], 2.3)
        transform = carla.Transform(loc, carla.Rotation(pitch=-10, yaw=180))
        if self.ground_camera is None:
            bp = self.world.get_blueprint_library().find("sensor.camera.rgb")
            bp.set_attribute("image_size_x", "1280")
            bp.set_attribute("image_size_y", "720")
            bp.set_attribute("fov", "90")
            self.ground_camera = self.world.spawn_actor(bp, transform)
            self.ground_camera.listen(lambda image: setattr(self, "ground_latest", image))
        else:
            self.ground_camera.set_transform(transform)
        deadline = time.time()+3
        while time.time() < deadline:
            if self.ground_latest and self.ground_latest.frame != self.ground_frame:
                image = self.ground_latest
                self.ground_frame = image.frame
                image.save_to_disk(str(self.run / "ground_frames" / f"ground_{tick:04d}.png"))
                return
            time.sleep(.01)

    def run_capture(self):
        (self.run / "director_frames").mkdir(exist_ok=True)
        (self.run / "air_frames").mkdir(exist_ok=True)
        (self.run / "ground_frames").mkdir(exist_ok=True)
        while self.running:
            snapshot = self.snapshot()
            if not snapshot or snapshot == self.previous_snapshot:
                time.sleep(.05)
                continue
            self.previous_snapshot = snapshot
            tick = snapshot["environment"]["tick"]
            agent_id, task = self.update_camera(snapshot)
            deadline = time.time()+3
            image = None
            while time.time() < deadline:
                with self.lock:
                    if self.latest and self.latest.frame != self.previous_frame:
                        image = self.latest
                        break
                time.sleep(.01)
            (self.run / "director_status.json").write_text(json.dumps({"tick": tick, "focus": agent_id, "latest_frame": self.latest.frame if self.latest else None, "has_image": bool(image)}))
            if image:
                self.previous_frame = image.frame
                path = self.run / "director_frames" / f"director_{tick:04d}.png"
                image.save_to_disk(str(path))
                record = {"tick": tick, "camera_frame": image.frame, "focus": agent_id,
                          "action": task["action"] if task else "completed", "image": str(path)}
                with (self.run / "director_frames" / "metadata.jsonl").open("a") as f:
                    f.write(json.dumps(record, ensure_ascii=False)+"\n")
                if tick % 6 == 0:
                    try:
                        self.air_capture(tick)
                        self.ground_capture(tick)
                    except Exception as exc:
                        with (self.run / "director_errors.jsonl").open("a") as f:
                            f.write(json.dumps({"tick": tick, "error": str(exc)})+"\n")
            else:
                time.sleep(.05)

    def close(self):
        if self.ground_camera is not None:
            self.ground_camera.stop()
            self.ground_camera.destroy()
        self.camera.stop()
        self.camera.destroy()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    args = parser.parse_args()
    director = Director(args.config)
    signal.signal(signal.SIGTERM, lambda *args: setattr(director, "running", False))
    try:
        director.run_capture()
    finally:
        director.close()
