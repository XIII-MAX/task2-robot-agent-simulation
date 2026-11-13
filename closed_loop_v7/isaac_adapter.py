"""Isaac Sim adapter for the handoff multi-agent orchestration.

The adapter isolates all Isaac Sim API usage behind a small, synchronous interface so the
existing closed-loop environment/agents can run against a photorealistic scene:

    position(agent_id)             -> (x, y)
    move(agent_id, (x, y))         -> teleports/kinematically advances a robot
    visible(agent_id, object_id)   -> sensor visibility (range + later ray/LOS)
    tick()                         -> one simulation step + camera updates
    capture(agent_id)              -> rendered RGB PNG path
    capture_overview()             -> top-down PNG path
    reset_episode() / close()

3DGS scene integration point: when a USD/USDZ scene path is supplied in the scenario
(``scene_usd``), it is referenced under /World/Scene; the rest of the API stays unchanged.
The initial implementation uses simple primitives so the orchestration loop can be tested
before task-1 delivers the 3DGS asset.
"""
from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

import numpy as np


class IsaacAdapter:
    def __init__(self, scenario: dict, output_dir: str):
        self.scenario = scenario
        self.output_dir = Path(output_dir)
        self.frame_dir = self.output_dir / "isaac_frames"
        self.frame_dir.mkdir(parents=True, exist_ok=True)
        self.closed = False
        self.tick_count = 0

        os.environ.setdefault("ACCEPT_EULA", "Y")
        os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")

        from isaacsim import SimulationApp

        self.app = SimulationApp({"headless": True})

        from isaacsim.core.api import World
        from isaacsim.core.api.objects import DynamicCuboid, VisualCuboid
        from isaacsim.core.utils.rotations import euler_angles_to_quat
        from isaacsim.sensors.camera import Camera

        self._np = np
        self._Camera = Camera
        self._quat = euler_angles_to_quat
        self._DynamicCuboid = DynamicCuboid
        self._VisualCuboid = VisualCuboid

        self.world = World(stage_units_in_meters=1.0)
        self.world.scene.add_default_ground_plane()
        self._add_light()

        self.agent_prims = {}
        self.agent_positions = {}
        self.agent_kinds = {}
        self.agent_targets = {}
        self.cameras = {}
        self.camera_specs = {}
        self.overview_camera = None
        self.object_prims = {}
        self.object_ids = []

        self._load_scene()
        self._setup_objects()
        self._setup_agents()
        self._setup_overview()
        self.world.reset()
        self._update_cameras()
        print(
            f"[isaac_adapter] ready agents={len(self.agent_positions)} objects={len(self.object_ids)}",
            flush=True,
        )

    def _add_light(self) -> None:
        try:
            import omni.kit.commands

            omni.kit.commands.execute("CreatePrim", prim_path="/World/Light", prim_type="DistantLight")
            from pxr import UsdLux

            stage = __import__("omni.usd", fromlist=["get_context"]).get_context().get_stage()
            light = UsdLux.DistantLight(stage.GetPrimAtPath("/World/Light"))
            light.GetIntensityAttr().Set(3000.0)
            light.GetColorAttr().Set((0.8, 0.8, 0.8))
            print("[isaac_adapter] distant light created", flush=True)
        except Exception as exc:
            print(f"[isaac_adapter] distant light unavailable: {exc}", flush=True)

    # ------------------------------------------------------------------
    # scene construction
    # ------------------------------------------------------------------
    def _load_scene(self) -> None:
        scene_usd = self.scenario.get("scene_usd")
        if not scene_usd:
            return
        path = Path(scene_usd)
        if not path.exists():
            print(f"[isaac_adapter] scene_usd missing: {path}", flush=True)
            return
        try:
            from isaacsim.core.utils.stage import add_reference_to_stage

            add_reference_to_stage(str(path), "/World/Scene")
            print(f"[isaac_adapter] referenced 3DGS/USD scene {path}", flush=True)
        except Exception as exc:
            print(f"[isaac_adapter] scene reference failed: {exc}", flush=True)

    def _setup_objects(self) -> None:
        starts = self.scenario.get("starts", [])
        del starts
        for index, (x, y) in enumerate(self.scenario.get("object_positions", []), start=1):
            oid = f"{self.scenario.get('object_prefix', 'P')}{index}"
            prim = self.world.scene.add(
                self._DynamicCuboid(
                    prim_path=f"/World/Objects/{oid}",
                    name=oid,
                    position=self._np.array([float(x), float(y), 0.8]),
                    scale=self._np.array([0.8, 0.8, 1.6]),
                    color=self._np.array([0.9, 0.15, 0.15]),
                )
            )
            self.object_prims[oid] = prim
            self.object_ids.append(oid)

    def _setup_agents(self) -> None:
        starts = self.scenario.get("starts", [])
        ground_count = int(self.scenario.get("ground_count", 4))
        aerial_count = int(self.scenario.get("aerial_count", 4))
        agent_ids = [f"G{i}" for i in range(1, ground_count + 1)] + [f"U{i}" for i in range(1, aerial_count + 1)]
        for index, agent_id in enumerate(agent_ids):
            if index >= len(starts):
                break
            kind = "ground" if agent_id.startswith("G") else "aerial"
            x, y = starts[index]
            z = 0.6 if kind == "ground" else 45.0 + 5 * (index - ground_count)
            color = self._np.array([0.15, 0.65, 0.95]) if kind == "ground" else self._np.array([0.95, 0.85, 0.20])
            if kind == "ground":
                prim = self.world.scene.add(
                    self._DynamicCuboid(
                        prim_path=f"/World/Agents/{agent_id}",
                        name=agent_id,
                        position=self._np.array([float(x), float(y), z]),
                        scale=self._np.array([1.2, 1.8, 0.8]),
                        color=color,
                    )
                )
            else:
                prim = self.world.scene.add(
                    self._VisualCuboid(
                        prim_path=f"/World/Agents/{agent_id}",
                        name=agent_id,
                        position=self._np.array([float(x), float(y), z]),
                        scale=self._np.array([2.0, 2.0, 0.4]),
                        color=color,
                    )
                )
            self.agent_prims[agent_id] = prim
            self.agent_positions[agent_id] = [float(x), float(y)]
            self.agent_kinds[agent_id] = kind
            self.agent_targets[agent_id] = [float(x), float(y)]

            camera = self._Camera(prim_path=f"/World/Cameras/{agent_id}", resolution=(640, 480))
            camera.initialize()
            self.cameras[agent_id] = camera
            self.camera_specs[agent_id] = kind

    def _setup_overview(self) -> None:
        area = self.scenario.get("area", [200, 200])
        cx, cy = float(area[0]) / 2.0, float(area[1]) / 2.0
        self.overview_camera = self._Camera(prim_path="/World/Cameras/overview", resolution=(1280, 720))
        self.overview_camera.initialize()
        self.overview_position = [cx, cy, 150.0]
        self.overview_camera.set_world_pose(
            position=self._np.array(self.overview_position),
            orientation=self._quat(self._np.array([-math.pi / 2.0, 0.0, 0.0])),
        )

    # ------------------------------------------------------------------
    # runtime API
    # ------------------------------------------------------------------
    def position(self, agent_id: str) -> list[float]:
        return list(self.agent_positions.get(agent_id, [0.0, 0.0]))

    def sensors(self, agent_id: str) -> dict:
        return {"sense_radius": self.scenario.get("sensor_radius", {}).get(self.agent_kinds.get(agent_id, "ground"), 45)}

    def visible(self, agent_id: str, object_id: str) -> bool:
        obj = self.object_prims.get(object_id)
        if obj is None:
            return False
        ax, ay = self.position(agent_id)
        ox, oy = self.object_positions.get(object_id, (0.0, 0.0))
        return math.hypot(ax - ox, ay - oy) <= self.sensors(agent_id)["sense_radius"]

    @property
    def object_positions(self) -> dict:
        if not hasattr(self, "_object_positions"):
            self._object_positions = {}
            for index, (x, y) in enumerate(self.scenario.get("object_positions", []), start=1):
                self._object_positions[f"{self.scenario.get('object_prefix', 'P')}{index}"] = (float(x), float(y))
        return self._object_positions

    def move(self, agent_id: str, target) -> None:
        if agent_id not in self.agent_positions:
            return
        tx, ty = float(target[0]), float(target[1])
        self.agent_targets[agent_id] = [tx, ty]

    def tick(self) -> None:
        # kinematic motion: move each robot toward its target at a bounded speed
        for agent_id, target in self.agent_targets.items():
            x, y = self.agent_positions[agent_id]
            kind = self.agent_kinds[agent_id]
            step = 14.0 if kind == "ground" else 26.0
            dx, dy = target[0] - x, target[1] - y
            distance = math.hypot(dx, dy)
            if distance > step:
                x, y = x + dx / distance * step, y + dy / distance * step
            else:
                x, y = target
            self.agent_positions[agent_id] = [x, y]
            z = 0.6 if kind == "ground" else 45.0 + 5 * (int(agent_id[1:]) - 1)
            self.agent_prims[agent_id].set_world_pose(self._np.array([x, y, z]))
        self.world.step(render=True)
        self.tick_count += 1
        self._update_cameras()
        if self.tick_count % 3 == 0:
            self.capture_overview()

    def _update_cameras(self) -> None:
        for agent_id, camera in self.cameras.items():
            x, y = self.agent_positions[agent_id]
            kind = self.camera_specs[agent_id]
            if kind == "ground":
                camera.set_world_pose(
                    position=self._np.array([x, y + 1.5, 3.0]),
                    orientation=self._quat(self._np.array([-0.25, 0.0, 0.0])),
                )
            else:
                camera.set_world_pose(
                    position=self._np.array([x, y, 50.0]),
                    orientation=self._quat(self._np.array([-0.9, 0.0, 0.0])),
                )

    def capture(self, agent_id: str) -> dict:
        camera = self.cameras.get(agent_id)
        if camera is None:
            return {"available": False, "reason": "unknown_agent"}
        rgba = camera.get_rgba()
        if rgba is None:
            return {"available": False, "reason": "no_rgba"}
        try:
            from PIL import Image

            image = Image.fromarray(np.asarray(rgba)[:, :, :3])
            out = self.frame_dir / f"{agent_id}_{self.tick_count:06d}.png"
            image.save(out)
            return {
                "available": True,
                "agent_id": agent_id,
                "tick": self.tick_count,
                "image_path": str(out),
                "evidence_type": "isaac_rendered_sensor_rgb",
                "frame": self.tick_count,
            }
        except Exception as exc:
            return {"available": False, "reason": f"capture_failed:{exc}"}

    def capture_overview(self) -> dict:
        if self.overview_camera is None:
            return {"available": False, "reason": "no_overview_camera"}
        rgba = self.overview_camera.get_rgba()
        if rgba is None:
            return {"available": False, "reason": "no_rgba"}
        try:
            from PIL import Image

            out = self.output_dir / "isaac_overview.png"
            Image.fromarray(np.asarray(rgba)[:, :, :3]).save(out)
            return {"available": True, "image_path": str(out), "tick": self.tick_count}
        except Exception as exc:
            return {"available": False, "reason": f"overview_failed:{exc}"}

    def simulation_manifest(self) -> dict:
        return {
            "map": "IsaacSim/SimplePlaceholder",
            "scene_asset": self.scenario.get("scene_usd", ""),
            "ground_control": "isaac_kinematic_placeholder",
            "aerial_control": "isaac_kinematic_placeholder",
            "sensor_mode": "isaac_camera_rgb",
            "actors": [{"role": f"{self.agent_kinds[a]}_agent", "agent_id": a} for a in self.agent_positions]
            + [{"role": "simulated_object", "object_id": o} for o in self.object_ids],
        }

    def reset_episode(self) -> None:
        starts = self.scenario.get("starts", [])
        for index, agent_id in enumerate(self.agent_positions):
            if index < len(starts):
                x, y = starts[index]
                self.agent_positions[agent_id] = [float(x), float(y)]
                self.agent_targets[agent_id] = [float(x), float(y)]
        self.world.reset()
        self._update_cameras()

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        try:
            self.app.close()
        except Exception:
            pass