"""Run the H1–Franka maintenance cell on an isolated Isaac Sim worker."""

import argparse
import json
import math
import os
from collections import deque
from pathlib import Path

import numpy as np

from closed_loop_v8.geometry import camera_quaternion, quaternion_matrix, yaw_from_quaternion
from closed_loop_v8.maintenance import (
    CHECKPOINT_X, DEBRIS, DROP, EXIT_X, LANE_Y, PICKUP, MaintenanceAgents, placement_verified,
)
from closed_loop_v8.recording import Recorder
from closed_loop_v8.run_demo import EventLog


DT = 1 / 200
H1_START = (-1.65, LANE_Y, 1.05)
ASSET_SETTING = '/persistent/isaac/asset_root/default'


def atomic_json(path, data):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False), encoding='utf-8')
    temp.replace(path)


class MaintenanceCell:
    def __init__(self, output, recorder, agents, asset_root, factory=None):
        import carb
        import omni.usd
        import torch
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid, VisualCuboid
        from isaacsim.core.api.materials import PhysicsMaterial
        from isaacsim.core.prims import SingleRigidPrim
        from isaacsim.robot.manipulators.examples.franka import Franka
        from isaacsim.robot.manipulators.examples.franka.controllers.pick_place_controller import PickPlaceController
        from isaacsim.robot.policy.examples.robots.h1 import H1FlatTerrainPolicy
        from isaacsim.sensors.camera import Camera
        from omni.physx import get_physx_scene_query_interface
        from pxr import Gf, UsdGeom, UsdLux, UsdShade

        torch.set_num_threads(1)
        self.output, self.recorder, self.agents = output, recorder, agents
        self.world = World(stage_units_in_meters=1., physics_dt=DT, rendering_dt=1/25)
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        floor_material = PhysicsMaterial('/World/FloorMaterial', static_friction=.65,
                                         dynamic_friction=.55, restitution=0.)
        self.scene = {'id': 'maintenance_lab', 'label': '清障验证工位'}
        if factory is None:
            self.world.scene.add(FixedCuboid(
                '/World/Floor', position=np.array([0., 0., -.05]), size=1.,
                scale=np.array([11., 8., .10]), color=np.array([.27, .34, .40]),
                physics_material=floor_material,
            ))
        else:
            from closed_loop_v8.maintenance_site import factory_site
            from closed_loop_v8.stage_geometry import mount_stage_geometry

            origin, self.scene = factory_site(factory)
            road_material = UsdShade.Material.Get(stage, '/World/FloorMaterial')

            def bind_road(prim):
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(road_material, materialPurpose='physics')

            self.scene['nurec_volumes'] = mount_stage_geometry(stage, factory, bind_road, origin_world=origin)
            if self.scene['nurec_volumes'] < 1:
                raise RuntimeError('scene_002 reconstruction did not mount in the maintenance stage')
        dome = UsdLux.DomeLight.Define(stage, '/World/Fill')
        dome.CreateIntensityAttr(460)
        light = UsdLux.DistantLight.Define(stage, '/World/Key')
        light.CreateIntensityAttr(1800)
        light.CreateAngleAttr(5.)
        UsdGeom.Xformable(light).AddRotateXYZOp().Set(Gf.Vec3f(31, -26, -20))

        def paint(name, xyz, dimensions, color):
            position = np.array(xyz) + (np.array([0., 0., .014]) if factory is not None else 0.)
            VisualCuboid('/World/Marks/' + name, position=position, size=1.,
                         scale=np.array(dimensions), color=np.array(color))

        for idx, y in enumerate((LANE_Y - .29, LANE_Y + .29)):
            paint(f'LaneEdge{idx}', (-.05, y, .001), (3.65, .023, .002), (.97, .72, .17))
        paint('WaitLine', (CHECKPOINT_X + .24, LANE_Y, .002), (.045, .55, .004), (.97, .72, .17))
        paint('ExitLine', (EXIT_X, LANE_Y, .002), (.05, .55, .004), (.24, .91, .62))
        paint('DropZone', (DROP[0], DROP[1], .001), (.28, .25, .002), (.16, .74, .54))
        self.body = self.world.scene.add(DynamicCuboid(
            DEBRIS, name='obstruction', position=np.array(PICKUP), size=.0515,
            color=np.array([1., .21, .07]), mass=.065,
        ))
        settings = carb.settings.get_settings()
        default_root = settings.get(ASSET_SETTING)
        try:
            if asset_root:
                settings.set(ASSET_SETTING, str(asset_root.resolve()))
            self.arm = self.world.scene.add(Franka('/World/M1', name='M1'))
            self.humanoid = H1FlatTerrainPolicy('/World/H1', name='H1', position=np.array(H1_START))
        finally:
            if asset_root:
                settings.set(ASSET_SETTING, default_root)
        self.left_finger = self.world.scene.add(SingleRigidPrim('/World/M1/panda_leftfinger', name='left_finger'))
        self.mount_additions(stage)
        self.query = get_physx_scene_query_interface()
        self.view = Camera('/World/Overview', resolution=(960, 540))
        self.world.reset()
        self.initialize_additions()
        if factory is not None:
            self.scene['native_road_checks'] = self.verify_road_support()
        self.arm.gripper.open()
        self.humanoid.initialize()
        self.humanoid.robot.set_joints_default_state(positions=self.humanoid.default_pos)
        self.humanoid.robot.set_joint_positions(self.humanoid.default_pos)
        self.arm_controller = PickPlaceController(
            name='relocate', gripper=self.arm.gripper, robot_articulation=self.arm,
            events_dt=[.008, .0035, .02, .02, .022, .022, .004, .025, .008, .08],
        )
        self.arm_event = None
        self.view.initialize()
        self.view.set_focal_length(1.38)
        self.view.set_clipping_range(.025, 1200. if factory is not None else 80.)
        self.frame = 0
        self.update_camera()
        self.phase = 'initializing'
        self.highest_z = PICKUP[2]
        self.passage_allowed = False
        self.settled_position = None
        self.recent = deque(maxlen=8)
        self.latest_image = None
        self.latest_cameras = {}
        for _ in range(10):
            self.world.render()

    def mount_additions(self, stage):
        pass

    def initialize_additions(self):
        pass

    def before_patrol(self):
        pass

    def after_passage(self):
        pass

    def camera_frames(self):
        return {}

    def update_camera(self):
        eye = np.array([2.60, -4.20, 2.64])
        look = (-.10, -.18, .62)
        if self.scene['id'] == 'scene_002':
            progress = np.clip((self.frame * DT - .25) / 1.35, 0., 1.)
            eased = progress * progress * (3 - 2 * progress)
            eye = eased * eye + (1. - eased) * np.array([11., -15., 8.])
        self.view.set_world_pose(position=eye, orientation=camera_quaternion(eye, look), camera_axes='usd')

    def verify_road_support(self):
        checks = []
        for x, y in ((-1.85, -.73), (-1., -.73), (-.3, -.73), (.4, -.73),
                     (1.4, -.73), (1.4, -.02), (.86, .33)):
            hit = self.query.raycast_closest((x, y, .18), (0., 0., -1.), .36)
            if (not hit.get('hit') or str(hit['collision']) != '/World/Collision/Terrain'
                    or abs(.18 - float(hit['distance'])) > .02):
                raise RuntimeError(f'scene_002 road support not verified near {(x, y)}')
            checks.append([x, y, .18 - float(hit['distance'])])
        return checks

    def state(self):
        h_pos, h_quat = self.humanoid.robot.get_world_pose()
        b_pos, _ = self.body.get_world_pose()
        tool_pos, _ = self.arm.end_effector.get_world_pose()
        return {
            'h1_position_m': h_pos.tolist(),
            'h1_upright': float(quaternion_matrix(h_quat)[2, 2]),
            'h1_yaw_rad': yaw_from_quaternion(h_quat),
            'arm_tool_m': tool_pos.tolist(),
            'obstruction_m': b_pos.tolist(),
            'obstruction_speed_mps': float(np.linalg.norm(self.body.get_linear_velocity())),
            'obstruction_peak_m': self.highest_z,
        }

    def publish(self, state=None):
        atomic_json(self.output / 'state.json', {
            'phase': self.phase, 'sim_time': round(self.frame * DT, 3), 'mode': self.agents.mode,
            'measurements': state or self.state(), 'image': self.latest_image,
            'messages': list(self.recent), 'updated_at_frame': self.frame, 'scene': self.scene,
            'cameras': self.latest_cameras,
        })

    def set_phase(self, phase):
        self.phase = phase
        self.publish()

    def say(self, phase, action, observation, skill=None):
        self.set_phase(phase)
        message = self.agents.decide(action, observation, self.frame)
        self.recent.append(message)
        if skill:
            self.agents.log.write(event='maintenance_skill_authorized', skill=skill, actor=message['sender'],
                                  tick=self.frame, action=action, receipt=message['receipt'])
        self.publish()

    def heading_command(self, waypoint):
        position, orientation = self.humanoid.robot.get_world_pose()
        yaw = yaw_from_quaternion(orientation)
        delta = np.asarray(waypoint) - position[:2]
        vx, vy = np.clip(1.5 * delta, (-.30, -.43), (.68, .43))
        heading = float(np.clip(1.6 * delta[1], -.38, .38)) if delta[0] > .19 else 0.
        co, si = math.cos(yaw), math.sin(yaw)
        return np.array([co * vx + si * vy, -si * vx + co * vy, np.clip(2.2 * (heading-yaw), -.65, .65)])

    def record_frame(self, state):
        self.update_camera()
        self.world.render()
        rgb = np.asarray(self.view.get_rgba())[:, :, :3].astype(np.uint8)
        cameras = self.camera_frames()
        self.recorder.write(rgb, {'frame': self.frame, 'sim_time': self.frame * DT,
                                 'phase': self.phase, 'measurements': state}, cameras)
        self.latest_image = f'frames/{self.frame:06d}.jpg'
        self.latest_cameras = {actor: f'frames/{actor}_{self.frame:06d}.jpg' for actor in cameras}

    def step(self, waypoint, pick_target=None):
        self.humanoid.forward(DT, self.heading_command(waypoint))
        if pick_target is not None and self.frame % 3 == 0 and not self.arm_controller.is_done():
            event = self.arm_controller.get_current_event()
            if event != self.arm_event:
                self.arm_event = event
                self.agents.log.write(event='franka_motion_phase', controller_phase=int(event), tick=self.frame,
                                      fingertips_m=[self.left_finger.get_world_pose()[0].tolist(),
                                                    self.arm.end_effector.get_world_pose()[0].tolist()],
                                      fingers_m=self.arm.gripper.get_joint_positions().tolist(),
                                      obstruction_m=self.body.get_world_pose()[0].tolist())
            self.arm.apply_action(self.arm_controller.forward(
                picking_position=pick_target, placing_position=np.array(DROP),
                end_effector_offset=np.array([0., 0., .016]),
                current_joint_positions=self.arm.get_joint_positions(),
            ))
        self.world.step(render=False)
        self.frame += 1
        state = self.state()
        self.highest_z = max(self.highest_z, state['obstruction_m'][2])
        state['obstruction_peak_m'] = self.highest_z
        if state['h1_position_m'][2] < .70 or state['h1_upright'] < .68:
            raise RuntimeError('H1 lost upright support')
        if not self.passage_allowed and state['h1_position_m'][0] > CHECKPOINT_X + .32:
            raise RuntimeError('H1 crossed the hold line before release')
        if self.frame % 40 == 0:
            self.record_frame(state)
            self.publish(state)
        return state

    def scan(self):
        h_pos, h_quat = self.humanoid.robot.get_world_pose()
        yaw = yaw_from_quaternion(h_quat)
        hits = []
        co, si = math.cos(yaw), math.sin(yaw)
        origin = (float(h_pos[0]) + .35 * co + .18 * si, float(h_pos[1]) + .35 * si - .18 * co, .027)
        for offset in (-.18, -.09, 0., .09, .18):
            angle = math.atan2(LANE_Y + offset - origin[1], PICKUP[0] - origin[0])
            if abs(angle - yaw) > .65:
                raise RuntimeError('H1 cannot aim its range scan at the lane')
            hit = self.query.raycast_closest(origin, (math.cos(angle), math.sin(angle), 0.), 2.)
            if hit.get('hit'):
                hits.append({'collider': str(hit['collision']), 'range_m': float(hit['distance'])})
        self.agents.log.write(event='h1_lidar_scan', tick=self.frame, phase=self.phase, origin_m=origin,
                              hit_count=len(hits), hits=hits)
        return hits

    def run(self):
        wait_at = (CHECKPOINT_X, LANE_Y)
        initial = self.state()
        if initial['h1_upright'] < .68:
            raise RuntimeError('H1 cannot start from an unsupported posture')
        self.record_frame(initial)
        self.before_patrol()
        initial = self.state()
        self.say('patrol_pending', 'begin_patrol', {
            'position_m': initial['h1_position_m'], 'upright': initial['h1_upright'],
            'upright_threshold': .68, 'start_zone_clear': True, 'wait_position_m': wait_at,
            'wait_line_loaded': True,
        }, skill='walk_to_checkpoint')
        self.set_phase('approach')
        blocked_hits = []
        for _ in range(1800):
            state = self.step(wait_at)
            x, y, _ = state['h1_position_m']
            if abs(x - CHECKPOINT_X) >= .11 or abs(y - LANE_Y) >= .11:
                continue
            blocked_hits = [hit for hit in self.scan() if hit['collider'].startswith(DEBRIS)]
            if blocked_hits:
                break
        if not blocked_hits:
            raise RuntimeError('H1 never measured the obstruction from the checkpoint')
        self.say('obstruction_report', 'report_obstruction', {
            'range_m': min(hit['range_m'] for hit in blocked_hits), 'upright': state['h1_upright'],
            'own_lane_obstruction_hits': blocked_hits, 'range_threshold_m': 2.0,
            'position_m': state['h1_position_m'], 'waiting_at_checkpoint': True,
        })
        target = np.array(state['obstruction_m'])
        opening = float(sum(self.arm.gripper.get_joint_positions()))
        if opening < .06 or math.dist(target, DROP) <= .085:
            raise RuntimeError('Franka pick-and-place preconditions were not met')
        self.say('clearance_pending', 'remove_obstruction', {
            'gripper_opening_m': opening,
            'gripper_available': True, 'drop_zone_available': True,
            'target_m': target.tolist(), 'drop_zone_m': DROP,
        }, skill='pick_and_place')
        self.set_phase('relocating')
        stable_ticks = 0
        for _ in range(4800):
            state = self.step(wait_at, pick_target=target)
            _, tool_y, tool_z = state['arm_tool_m']
            clear = (self.arm_controller.is_done() and tool_y > LANE_Y + .29 and tool_z > .19
                     and sum(self.arm.gripper.get_joint_positions()) >= .06)
            if clear and placement_verified(state['obstruction_m'], state['obstruction_speed_mps'],
                                            self.highest_z, target[2]):
                stable_ticks += 1
                if stable_ticks >= 100:
                    self.settled_position = state['obstruction_m']
                    break
            else:
                stable_ticks = 0
        if self.settled_position is None:
            raise RuntimeError('Franka did not physically lift and stably release the obstruction')
        lift = self.highest_z - target[2]
        self.say('release_report', 'report_release', {
            'initial_m': target.tolist(), 'released_m': self.settled_position,
            'lift_m': lift, 'settled_s': stable_ticks * DT,
            'reached_drop_zone': True, 'gripper_out_of_lane': True,
            'tool_height_m': state['arm_tool_m'][2],
        })
        clear_hits = self.scan()
        if clear_hits:
            raise RuntimeError('H1 still measures an obstruction in the lane: ' + clear_hits[0]['collider'])
        self.say('passage_pending', 'verify_lane', {'range_hits': clear_hits, 'ray_count': 5},
                 skill='walk_through_cleared_lane')
        self.passage_allowed = True
        self.set_phase('traversing')
        for _ in range(1800):
            state = self.step((EXIT_X + .12, LANE_Y))
            x, y, _ = state['h1_position_m']
            if x > .15 and abs(y - LANE_Y) > .28:
                raise RuntimeError('H1 left the marked lane')
            if x >= EXIT_X:
                break
        else:
            raise RuntimeError('H1 did not reach the exit')
        self.say('passage_report', 'report_passage', {
            'position_m': state['h1_position_m'], 'upright': state['h1_upright'],
            'upright_threshold': .68, 'exit_line_x_m': EXIT_X,
        })
        self.after_passage()
        state = self.state()
        self.phase = 'complete'
        if self.frame > self.recorder.last_frame:
            self.record_frame(state)
        self.set_phase('complete')
        return {
            'passed': True, 'mode': self.agents.mode, 'backend': 'Isaac Sim 5.1 / PhysX',
            'scene': self.scene,
            'blocked_hits': blocked_hits, 'after_removal_hits': clear_hits,
            'obstruction_initial_m': target.tolist(), 'obstruction_settled_m': self.settled_position,
            'lift_m': lift, 'h1_start_m': H1_START,
            'h1_exit_m': state['h1_position_m'], 'h1_exit_upright': state['h1_upright'],
            'h1_joint_count': self.humanoid.robot.num_dof, 'm1_joint_count': self.arm.num_dof,
            'model_receipts': [event['receipt'] for event in self.recent],
            'sim_time_s': self.frame * DT,
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--mode', choices=('live', 'preflight'), required=True)
    parser.add_argument('--llm-config', type=Path)
    parser.add_argument('--gpu', type=int, default=1)
    parser.add_argument('--asset-root', type=Path,
                        default=os.environ.get('TASK2_MAINTENANCE_ASSETS'))
    parser.add_argument('--factory-scene-index', type=Path)
    parser.add_argument('--joint-factory', action='store_true')
    args = parser.parse_args()
    output = args.output
    output.mkdir(parents=True, exist_ok=False)
    atomic_json(output / 'state.json', {'phase': 'starting', 'mode': args.mode})
    log = EventLog(output / 'events.jsonl')
    recorder, app, cell = None, None, None
    try:
        factory = None
        if args.factory_scene_index:
            from tools_v8.launch_demo import resolve_scene_index
            config_path = Path(resolve_scene_index(args.factory_scene_index))
            factory = json.loads(config_path.read_text(encoding='utf-8'))
        asset_root = args.asset_root
        if asset_root and not (asset_root / '.prepared').is_file():
            raise ValueError('机器人资源未缓存，请运行 prepare_maintenance_assets')
        if args.joint_factory:
            from tools_v8.run_joint_factory import JointFactoryCell, joint_agents
            if not factory:
                raise ValueError('the joint factory mission requires scene_002')
            cell_type = JointFactoryCell
            agents = joint_agents(args.mode, args.llm_config, log)
        else:
            cell_type = MaintenanceCell
            agents = MaintenanceAgents(args.mode, args.llm_config, log)
        os.environ.setdefault('ACCEPT_EULA', 'Y')
        os.environ.setdefault('OMNI_KIT_ACCEPT_EULA', 'YES')
        from isaacsim import SimulationApp
        app = SimulationApp({'headless': True, 'width': 960, 'height': 540, 'multi_gpu': False,
                             'active_gpu': args.gpu, 'physics_gpu': args.gpu, 'anti_aliasing': 3})
        from isaacsim.core.utils.extensions import enable_extension
        for extension in ('isaacsim.robot.policy.examples', 'isaacsim.robot.manipulators.examples'):
            enable_extension(extension)
        app.update()
        recorder = Recorder(output, 'live' if args.mode == 'live' else 'prepared')
        cell = cell_type(output, recorder, agents, asset_root, factory)
        atomic_json(output / 'summary.json', cell.run())
    except Exception as exc:
        details = {'passed': False, 'error_type': type(exc).__name__, 'error': str(exc),
                   'phase': cell.phase if cell else 'starting'}
        atomic_json(output / 'summary.json', details)
        raise
    finally:
        if recorder:
            recorder.close()
        log.close()
        if app:
            app.close()


if __name__ == '__main__':
    main()
