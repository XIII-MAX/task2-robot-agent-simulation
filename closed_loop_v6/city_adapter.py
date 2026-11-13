import json
import math
import os
import sys
import time
from pathlib import Path


def load_modules():
    root = Path(os.environ["CITY_SIM_ROOT"])
    sys.path.insert(0, str(root / "PythonAPI/carla"))
    import carla
    airsim = None
    if os.environ.get("CITY_AERIAL_MODE", "native") == "native":
        import airsim
    return carla, airsim


class CityAdapter:
    def __init__(self, scenario, output_dir):
        self.carla, self.airsim = load_modules()
        self.scenario = scenario
        self.scenario["buildings"] = []
        self.output_dir = Path(output_dir).resolve()
        self.client = self.carla.Client(os.environ.get("CITY_SIM_HOST", "127.0.0.1"), int(os.environ.get("CITY_SIM_PORT", "2000")))
        self.client.set_timeout(90)
        self.world = self.client.get_world()
        self.map = self.world.get_map()
        self.blueprints = self.world.get_blueprint_library()
        self.actors, self.targets, self.paths = {}, {}, {}
        self.control_debug = {}
        self.previous_positions = {}
        self.air_origins, self.air_futures = {}, {}
        self.cameras, self.camera_images = {}, {}
        self.aerial_mode = os.environ.get("CITY_AERIAL_MODE", "native")
        self.air_cameras, self.air_positions, self.air_targets = {}, {}, {}
        self.last_overview = None
        spawn_points = self.map.get_spawn_points()
        xs = [p.location.x for p in spawn_points]
        ys = [p.location.y for p in spawn_points]
        self.bounds = [min(xs), min(ys), max(xs), max(ys)]
        self.center = [(min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2]
        anchor = self.nearest_road(self.carla.Location(*self.center, 0))
        self.center = [anchor.x, anchor.y]
        extent = float(os.environ.get("CITY_SCENE_EXTENT", "120"))
        area = scenario.get("area", [1000, 1000])
        self.grid_center = [area[0] / 2, area[1] / 2]
        self.scale = min(extent / area[0], extent / area[1],
                         (max(xs) - min(xs)) / area[0] * .88, (max(ys) - min(ys)) / area[1] * .88)
        if self.scale <= 0:
            raise RuntimeError("city map has no valid road extent")
        self.actor_log = []
        self.sync = False
        self.setup_objects()
        self.setup_agents()
        self.setup_overview()
        self.apply_sync()
        self.log = {"map": self.map.name, "road_bounds": self.bounds,
                    "effective_grid_side_m": scenario.get("area", [1000, 1000])[0] * self.scale,
                    "ground_control": "carla_vehicle_pure_pursuit_road_paths",
                    "aerial_control": "native_multirotor_api" if self.aerial_mode == "native" else "kinematic_camera_agent_no_rotor_dynamics",
                    "coordinate_transform": {"center": self.center, "scale": self.scale},
                    "actors": self.actor_log}

    def location(self, x, y, z=.5):
        return self.carla.Location(self.center[0] + (x - self.grid_center[0]) * self.scale,
                                   self.center[1] + (y - self.grid_center[1]) * self.scale, z)

    def xy(self, location):
        return [self.grid_center[0] + (location.x - self.center[0]) / self.scale,
                self.grid_center[1] + (location.y - self.center[1]) / self.scale]

    def nearest_road(self, location):
        waypoint = self.map.get_waypoint(location, project_to_road=True,
                                         lane_type=self.carla.LaneType.Driving)
        if waypoint is None:
            raise RuntimeError(f"no road near {location}")
        return waypoint.transform.location

    def snap(self, point):
        loc = self.nearest_road(self.location(*point))
        return self.xy(loc)

    def setup_objects(self):
        for obj in self.scenario["object_positions"]:
            loc = self.nearest_road(self.location(*obj))
            bp = self.blueprints.find("walker.pedestrian.0001")
            actor = self.world.try_spawn_actor(bp, self.carla.Transform(loc + self.carla.Location(z=.8)))
            if actor is None:
                raise RuntimeError("could not place simulated person")
            actor.set_simulate_physics(False)
            self.targets[str(len(self.targets) + 1)] = actor
            self.actor_log.append({"role": "simulated_person", "actor_id": actor.id,
                                   "type_id": actor.type_id, "grid_position": self.xy(actor.get_location())})
        self.scenario["object_positions"] = [self.xy(actor.get_location()) for actor in self.targets.values()]
        for task in self.scenario["initial_tasks"]:
            task["target"] = self.snap(task["target"])
            task["waypoints"] = [self.snap(p) for p in task.get("waypoints", [])]
        self.scenario["starts"] = [self.snap(p) for p in self.scenario["starts"]]
        self.scenario["target_overrides"] = {key: self.snap(value) for key, value in self.scenario.get("target_overrides", {}).items()}

    def setup_agents(self):
        for index in range(self.scenario.get("ground_count", 4)):
            point = self.scenario["starts"][index]
            loc = self.nearest_road(self.location(*point))
            bp = self.blueprints.find("vehicle.tesla.model3")
            bp.set_attribute("role_name", f"G{index + 1}")
            bp.set_attribute("color", ["0,180,220", "70,200,120", "245,165,50", "160,105,230"][index])
            waypoint = self.map.get_waypoint(loc, project_to_road=True, lane_type=self.carla.LaneType.Driving)
            actor = self.world.try_spawn_actor(bp, self.carla.Transform(loc + self.carla.Location(z=2), waypoint.transform.rotation))
            if actor is None:
                raise RuntimeError(f"could not spawn ground actor G{index + 1}")
            self.actors[f"G{index + 1}"] = actor
            self.actor_log.append({"role": "ground_agent", "agent_id": f"G{index + 1}",
                                   "actor_id": actor.id, "type_id": actor.type_id})
        self.setup_air_agents()

    def setup_air_agents(self):
        if self.aerial_mode == "kinematic":
            for index in range(self.scenario.get("ground_count", 4), self.scenario.get("ground_count", 4) + self.scenario.get("aerial_count", 4)):
                name = f"U{index - len(self.actors) + 1}"
                loc = self.location(*self.scenario["starts"][index], z=45 + 5 * (index - 4))
                bp = self.blueprints.find("sensor.camera.rgb")
                bp.set_attribute("image_size_x", "1280")
                bp.set_attribute("image_size_y", "720")
                camera = self.world.spawn_actor(bp, self.carla.Transform(loc, self.carla.Rotation(pitch=-65)))
                self.air_cameras[name] = camera
                self.air_positions[name] = loc
                self.air_targets[name] = loc
                self.actor_log.append({"role": "aerial_agent", "agent_id": name, "actor_id": camera.id,
                                       "type_id": camera.type_id, "motion_model": "kinematic_camera_no_rotor_dynamics"})
            return
        self.air = self.airsim.MultirotorClient(ip=os.environ.get("CITY_SIM_HOST", "127.0.0.1"),
                                               port=int(os.environ.get("CITY_AIRSIM_PORT", "41451")), timeout_value=60)
        self.air.confirmConnection()
        vehicles = self.air.listVehicles()
        if not set(f"U{i}" for i in range(1, self.scenario.get("aerial_count", 4) + 1)) <= set(vehicles):
            raise RuntimeError(f"four independent aerial vehicles required, simulator exposes {vehicles}")
        native_drones = [a for a in self.world.get_actors() if "drone" in a.type_id.lower() or "airsim" in a.type_id.lower()]
        for index in range(1, self.scenario.get("aerial_count", 4) + 1):
            name = f"U{index}"
            self.air.enableApiControl(True, name)
            self.air.armDisarm(True, name)
            position = self.air.getMultirotorState(vehicle_name=name).kinematics_estimated.position
            actor = min(native_drones, key=lambda a: (a.get_location().x - position.x) ** 2 +
                        (a.get_location().y - position.y) ** 2, default=None)
            if actor:
                loc = actor.get_location()
                self.air_origins[name] = [loc.x - position.x, loc.y - position.y, loc.z + position.z]
                self.actor_log.append({"role": "aerial_agent", "agent_id": name, "actor_id": actor.id,
                                       "type_id": actor.type_id, "native_vehicle": True})
            else:
                self.air_origins[name] = [0, 0, 0]
                self.actor_log.append({"role": "aerial_agent", "agent_id": name,
                                       "native_vehicle": True, "pose_source": "airsim_kinematics"})
        futures = [self.air.takeoffAsync(vehicle_name=f"U{i}") for i in range(1, self.scenario.get("aerial_count", 4) + 1)]
        for future in futures:
            future.join()
        for index in range(self.scenario.get("ground_count", 4), self.scenario.get("ground_count", 4) + self.scenario.get("aerial_count", 4)):
            name = f"U{index - 3}"
            target = self.location(*self.scenario["starts"][index], z=45 + 5 * (index - 4))
            self.move_air(name, target)

    def apply_sync(self):
        settings = self.world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = .1
        self.world.apply_settings(settings)
        self.tm = self.client.get_trafficmanager(8000)
        self.tm.set_synchronous_mode(True)
        self.tm.set_global_distance_to_leading_vehicle(5)
        self.sync = True

    def setup_overview(self):
        bp = self.blueprints.find("sensor.camera.rgb")
        bp.set_attribute("image_size_x", "1280")
        bp.set_attribute("image_size_y", "720")
        bp.set_attribute("fov", "90")
        loc = self.location(self.grid_center[0]-110, self.grid_center[1]-110, 75)
        rotation = self.carla.Rotation(pitch=-48, yaw=45)
        self.overview = self.world.spawn_actor(bp, self.carla.Transform(loc, rotation))

    def move_ground(self, agent_id, point):
        actor = self.actors[agent_id]
        destination = self.nearest_road(self.location(*point))
        target = tuple(round(v, 2) for v in self.xy(destination))
        if self.paths.get(agent_id, {}).get("target") != target:
            from agents.navigation.global_route_planner import GlobalRoutePlanner
            planner = GlobalRoutePlanner(self.map, 2.0)
            route = planner.trace_route(actor.get_location(), destination)
            locations = [waypoint.transform.location for waypoint, _ in route]
            self.paths[agent_id] = {"target": target, "waypoints": locations}
        waypoints = self.paths[agent_id]["waypoints"]
        current = actor.get_location()
        if abs(destination.y-current.y) < 3 and abs(destination.x-current.x) < 60:
            waypoints = [destination]
        while waypoints and math.hypot(current.x-waypoints[0].x, current.y-waypoints[0].y) < 4:
            waypoints.pop(0)
        if not waypoints:
            self.control_debug[agent_id] = {"reason": "empty_path", "target": target, "z": current.z}
            actor.apply_control(self.carla.VehicleControl(throttle=0, steer=0, brake=.5, reverse=False))
            return True
        waypoint = waypoints[0]
        dx, dy = waypoint.x-current.x, waypoint.y-current.y
        desired = math.atan2(dy, dx)
        yaw = math.radians(actor.get_transform().rotation.yaw)
        angle = (desired-yaw+math.pi) % (2*math.pi) - math.pi
        velocity = actor.get_velocity()
        speed = math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)
        throttle = .48 if abs(angle) < 1.3 else .35
        reverse = abs(angle) > 2.35 and abs(dy) < 3
        control = self.carla.VehicleControl(throttle=throttle,
            steer=0 if reverse else max(-.65, min(.65, angle*1.2)),
            brake=.25 if speed > 6 else 0, reverse=reverse)
        actor.apply_control(control)
        applied = actor.get_control()
        self.control_debug[agent_id] = {"target": target, "remaining": len(waypoints), "angle": angle,
            "throttle": applied.throttle, "steer": applied.steer, "brake": applied.brake, "reverse": applied.reverse,
            "speed": speed, "z": current.z, "physics": getattr(actor, "is_dormant", None)}
        return True

    def move_air(self, agent_id, location):
        origin = self.air_origins[agent_id]
        destination = self.airsim.Vector3r(location.x - origin[0], location.y - origin[1], -(location.z - origin[2]))
        self.air_futures[agent_id] = self.air.moveToPositionAsync(destination.x, destination.y, destination.z,
                                                                 9, vehicle_name=agent_id)
        return True

    def move(self, agent_id, point):
        if agent_id.startswith("G"):
            return self.move_ground(agent_id, point)
        target = self.location(*point, z=45 + 5 * (int(agent_id[1:]) - 1))
        if self.aerial_mode == "kinematic":
            self.air_targets[agent_id] = target
            return True
        return self.move_air(agent_id, target)

    def draw_overlays(self):
        debug = self.world.debug
        for agent_id, actor in self.actors.items():
            debug.draw_string(actor.get_location() + self.carla.Location(z=2), agent_id, False,
                              self.carla.Color(20, 220, 240), .22)
        for agent_id, loc in self.air_positions.items():
            debug.draw_string(loc, agent_id, False, self.carla.Color(255, 210, 50), .22)
        for index, actor in enumerate(self.targets.values(), 1):
            debug.draw_string(actor.get_location() + self.carla.Location(z=1.5), f"P{index}", False,
                              self.carla.Color(255, 70, 70), .22)

    def tick(self):
        self.draw_overlays()
        self.world.tick()
        distances = {}
        for agent_id, actor in self.actors.items():
            position = self.xy(actor.get_location())
            previous = self.previous_positions.get(agent_id, position)
            distances[agent_id] = math.hypot(previous[0]-position[0], previous[1]-position[1])
            self.previous_positions[agent_id] = position
        if self.aerial_mode == "kinematic":
            for agent_id, current in self.air_positions.items():
                target = self.air_targets[agent_id]
                delta = self.carla.Vector3D(target.x-current.x, target.y-current.y, target.z-current.z)
                length = math.sqrt(delta.x**2 + delta.y**2 + delta.z**2)
                ratio = min(1, .9 / max(length, 1e-9))
                destination = self.carla.Location(current.x+delta.x*ratio, current.y+delta.y*ratio, current.z+delta.z*ratio)
                yaw = math.degrees(math.atan2(delta.y, delta.x))
                self.air_cameras[agent_id].set_transform(self.carla.Transform(destination, self.carla.Rotation(pitch=-65, yaw=yaw)))
                self.air_positions[agent_id] = destination
                position = self.xy(destination)
                previous = self.previous_positions.get(agent_id, position)
                distances[agent_id] = math.hypot(previous[0]-position[0], previous[1]-position[1])
                self.previous_positions[agent_id] = position
            return distances
        for index in range(1, self.scenario.get("aerial_count", 4) + 1):
            agent_id = f"U{index}"
            state = self.air.getMultirotorState(vehicle_name=agent_id)
            position = state.kinematics_estimated.position
            origin = self.air_origins[agent_id]
            loc = self.carla.Location(position.x + origin[0], position.y + origin[1], -position.z + origin[2])
            xy = self.xy(loc)
            previous = self.previous_positions.get(agent_id, xy)
            distances[agent_id] = math.hypot(previous[0]-xy[0], previous[1]-xy[1])
            self.previous_positions[agent_id] = xy
        return distances

    def position(self, agent_id):
        if self.aerial_mode == "kinematic" and agent_id.startswith("U"):
            return self.xy(self.air_positions[agent_id])
        if agent_id.startswith("G"):
            return self.xy(self.actors[agent_id].get_location())
        state = self.air.getMultirotorState(vehicle_name=agent_id)
        p = state.kinematics_estimated.position
        origin = self.air_origins[agent_id]
        return self.xy(self.carla.Location(p.x + origin[0], p.y + origin[1], -p.z + origin[2]))

    def visible(self, agent_id, object_id):
        actor = self.targets[str(int(object_id[1:]))]
        if agent_id.startswith("U") and self.aerial_mode == "kinematic":
            start = self.air_positions[agent_id]
        else:
            start = self.actors[agent_id].get_location() + self.carla.Location(z=1.6)
        end = actor.get_location() + self.carla.Location(z=1)
        for hit in self.world.cast_ray(start, end):
            point = hit.location
            distance = math.sqrt((point.x-end.x)**2 + (point.y-end.y)**2 + (point.z-end.z)**2)
            if distance > 2.5:
                return False
        return True

    def aim_at_nearest_target(self, agent_id):
        camera = self.air_cameras[agent_id]
        current = self.air_positions[agent_id]
        target = min(self.targets.values(), key=lambda actor: actor.get_location().distance(current)).get_location() + self.carla.Location(z=1)
        delta = target - current
        yaw = math.degrees(math.atan2(delta.y, delta.x))
        pitch = math.degrees(math.atan2(delta.z, math.hypot(delta.x, delta.y)))
        camera.set_transform(self.carla.Transform(current, self.carla.Rotation(pitch=pitch, yaw=yaw)))

    def capture(self, agent_id):
        if self.aerial_mode == "kinematic" and agent_id.startswith("U"):
            camera = self.air_cameras[agent_id]
            self.aim_at_nearest_target(agent_id)
            if agent_id not in self.cameras:
                self.cameras[agent_id] = camera
                camera.listen(lambda image, name=agent_id: self.camera_images.__setitem__(name, image))
            for _ in range(3):
                self.world.tick()
                if self.camera_images.get(agent_id) is not None:
                    break
            deadline = time.time() + 10
            while self.camera_images.get(agent_id) is None and time.time() < deadline:
                time.sleep(.01)
            image = self.camera_images.get(agent_id)
            if image is None:
                raise RuntimeError("aerial camera frame not received")
            path = self.output_dir / f"{agent_id}_camera_{self.world.get_snapshot().frame}.png"
            image.save_to_disk(str(path))
            return str(path)
        if agent_id.startswith("U"):
            response = self.air.simGetImages([self.airsim.ImageRequest("0", self.airsim.ImageType.Scene, False, False)],
                                             vehicle_name=agent_id)[0]
            path = self.output_dir / f"{agent_id}_camera_{self.world.get_snapshot().frame}.png"
            path.write_bytes(response.image_data_uint8)
            return str(path)
        if agent_id not in self.cameras:
            bp = self.blueprints.find("sensor.camera.rgb")
            bp.set_attribute("image_size_x", "1280")
            bp.set_attribute("image_size_y", "720")
            actor = self.actors[agent_id]
            camera = self.world.spawn_actor(bp, self.carla.Transform(self.carla.Location(x=-5, z=2.4),
                                                                     self.carla.Rotation(pitch=-12)), attach_to=actor)
            self.cameras[agent_id] = camera
            camera.listen(lambda image, name=agent_id: self.camera_images.__setitem__(name, image))
        self.world.tick()
        deadline = time.time() + 10
        while self.camera_images.get(agent_id) is None and time.time() < deadline:
            time.sleep(.01)
        image = self.camera_images.get(agent_id)
        if image is None:
            raise RuntimeError("camera frame not received")
        path = self.output_dir / f"{agent_id}_camera_{self.world.get_snapshot().frame}.png"
        image.save_to_disk(str(path))
        return str(path)

    def save_overview(self, tick):
        if self.last_overview is not None:
            self.last_overview.save_to_disk(str(self.output_dir / "frames" / f"city_{tick:04d}.png"))

    def capture_overview(self):
        if self.last_overview is None:
            self.overview.listen(lambda image: setattr(self, "last_overview", image))
        for _ in range(3):
            self.world.tick()
            if self.last_overview is not None:
                break
        deadline = time.time() + 10
        while self.last_overview is None and time.time() < deadline:
            time.sleep(.01)
        if self.last_overview is None:
            raise RuntimeError("overview frame not received")
        path = self.output_dir / "city_overview.png"
        self.last_overview.save_to_disk(str(path))
        return str(path)

    def reset_episode(self):
        self.paths.clear()
        self.previous_positions.clear()
        self.camera_images.clear()
        self.control_debug.clear()
        for index, actor in self.actors.items():
            loc = self.nearest_road(self.location(*self.scenario["starts"][int(index[1:])-1]))
            waypoint = self.map.get_waypoint(loc, project_to_road=True, lane_type=self.carla.LaneType.Driving)
            actor.set_transform(self.carla.Transform(loc + self.carla.Location(z=2), waypoint.transform.rotation))
            actor.apply_control(self.carla.VehicleControl(throttle=0, steer=0, brake=1))
        for index, camera in self.air_cameras.items():
            start = self.scenario["starts"][self.scenario.get("ground_count", 4) + int(index[1:]) - 1]
            loc = self.location(*start, z=45 + 5 * (int(index[1:]) - 1))
            camera.set_transform(self.carla.Transform(loc, self.carla.Rotation(pitch=-65)))
            self.air_positions[index] = loc
            self.air_targets[index] = loc
        self.world.tick()

    def close(self):
        if self.sync:
            settings = self.world.get_settings()
            settings.synchronous_mode = False
            self.world.apply_settings(settings)
        for camera in list(set(self.cameras.values()) | set(self.air_cameras.values()) | {self.overview}):
            camera.stop()
            camera.destroy()
        for actor in list(self.actors.values()) + list(self.targets.values()):
            actor.destroy()
