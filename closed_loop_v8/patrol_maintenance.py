"""Deploy two additional physical Agents after a sighting in the patrol world."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import math
import os

import numpy as np

from .geometry import quaternion_matrix, yaw_from_quaternion
from .maintenance import ACTIONS, CHECKPOINT_X, DROP, EXIT_X, LANE_Y, PICKUP, POLICY, MaintenanceAgents, placement_verified
from .maintenance_site import factory_site, plan_incident_site


ACTORS = {'H1': '人形机器人', 'M1': 'Franka 机械臂'}
DEBRIS_PATH = '/World/PatrolMaintenance/Obstruction'
ROOT = '/World/PatrolMaintenance'
ASSET_SETTING = '/persistent/isaac/asset_root/default'
START = (-1.65, LANE_Y, 1.05)
WAIT = (CHECKPOINT_X, LANE_Y)
STAGING_SECONDS = 2.8
CONTINUE_PATROL = 'continue_lane_patrol'
PATROL_CHECKPOINTS = (WAIT, (EXIT_X + .12, LANE_Y))


def enabled(config):
    if config.get('scene_id') == 'scene_001':
        return bool(config.get('vision_maintenance'))
    return config.get('scene_id') == 'scene_002' and bool(config.get('long_road_navigation'))


class PatrolMaintenance:
    def __init__(self, adapter, mode, profiles, log, *, interaction_asset=None):
        self.adapter = adapter
        self.log = log
        self.mode = mode
        self.profiles = profiles
        self.cancel_requested = None
        self.phase = 'standby'
        self.deployed_at = None
        self.dispatched_at = None
        self.origin = None
        self.error = None
        self.report = None
        self.incident_id = 'T1'
        self.collider = DEBRIS_PATH
        self.tracked_object = False
        self.interaction_asset = interaction_asset
        self.site = None
        self.entry = START
        self.drop = DROP
        self.h1_confirmed = False
        self.grasp_verified = False
        self.messages = []
        self.rows = {}
        self.pool = None
        self.future = None
        self.action = None
        self.action_started = 0.
        self.ready = False
        self.markings_ready = False
        self.waypoint = START[:2]
        self.pick = None
        self.pick_ticks = 0
        self.settled_since = None
        self.highest_z = PICKUP[2]
        self.receivers = []
        self.patrol_phase = 'standby'
        self.patrol_error = None
        self.patrol_index = 0
        self.patrol_visits = 0
        self.patrol_best_distance = math.inf
        self.patrol_progress_at = None

    @property
    def complete(self):
        return self.phase == 'released'

    def deploy(self, observation, start_receipt, states, now, tick):
        if self.phase != 'standby':
            return
        observer = observation['observer']
        tracked = observation.get('source') == 'vision_and_calibrated_range'
        vision_receipt = observation.get('vision_receipt') or {}
        verified = (vision_receipt.get('owner') == observer and vision_receipt.get('mode') == 'live'
                    and vision_receipt.get('response_id') and observation.get('collider')
                    and observation.get('range_hits', 0) >= 2) if tracked else (
                    observation.get('id') == 'T1' and observation.get('ray_hit_path'))
        if start_receipt.get('owner') != observer or not verified:
            raise ValueError('maintenance deployment requires a patrol Agent and native sighting')
        if tracked:
            from omni.physx import get_physx_scene_query_interface

            self.query = get_physx_scene_query_interface()
            recovery = {}
            if self.interaction_asset:
                recovery = dict(recovery_xy=self.interaction_asset['recovery_xy_m'],
                                recovery_height=self.interaction_asset['dimensions_m'][2]/2)
            self.site = plan_incident_site(self.adapter.surface_map, observation['position'],
                                           [s['position'] for s in states.values() if s['kind']=='ground'],
                                           self._native_support, **recovery)
            self.origin = np.asarray(self.site.base)
            self.entry = (np.asarray(self.site.entry)-self.origin).tolist()
            self.drop = (np.asarray(self.site.drop)-self.origin).tolist()
            self.collider = observation['collider']
        else:
            self.origin, _ = factory_site(self.adapter.scenario)
        self.tracked_object = tracked
        self.incident_id = observation['id']
        self.waypoint = self.entry[:2]
        self.phase = 'dispatching'
        self.dispatched_at = now
        self.report = dict(observation)
        self.camera_before_dispatch = tuple(np.array(self.adapter.scenario.get(key, default), dtype=float)
                                            for key, default in (('camera_eye', (6., -8., 7.)),
                                                                 ('camera_target', (0., 0., 0.))))
        self.receivers = sorted(a for a, s in states.items() if s['kind'] == 'ground')
        recipients = tuple(dict.fromkeys(('M1', observer, *self.receivers)))
        policies = dict(POLICY, begin_patrol=f'收到本轮巡检 {self.incident_id} 报告，且本机直立、等待线已加载时，走到本地等待线复核。')
        if tracked:
            policies['remove_obstruction'] = (
                '固定底座必须位于已核验的抓取工位，回收位在机械臂可达范围内。'
                '本机已到工位、夹爪张开、回收位可用，且 H1 回执明确授予本次同一物体的抓移许可时，可以执行。'
            )
        policies[CONTINUE_PATROL] = ('只有通道已复验放行、两处巡检点均在已验证支撑面、'
                                      '本机直立，才可授权在两点之间反复巡检，遇邻车先让行。')
        actions = dict(ACTIONS)
        actions[CONTINUE_PATROL] = ('H1', '接续已验证通道的循环巡检，保持与其他机器人安全间距。')
        self.agents = MaintenanceAgents(self.mode, self.profiles, self.log, actions=actions, policies=policies,
                                        destinations={'report_passage': recipients, CONTINUE_PATROL: recipients})
        for client in self.agents.clients.values():
            client.cancel_requested = self.cancel_requested
        self.agents.outbox[observer] = [{
            'sender': observer, 'recipients': list(ACTORS), 'action': 'native_patrol_sighting',
            'message': f'巡检发现 {self.incident_id} 异常，请复核指定通道并清除同一阻塞物。',
            'evidence': self.report, 'tick': tick, 'receipt': vision_receipt if tracked else start_receipt,
        }]
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.log.write(event='patrol_maintenance_dispatched', source=observer, recipients=list(ACTORS),
                       sim_time=now, observation=self.report, search_authorization=start_receipt,
                       worksite_world=self.origin.tolist(), deployment_anchors=self.snapshot()['deployment_anchors'],
                       plan_source='localized_incident_and_native_support' if tracked else 'legacy_worksite')
        self.messages.append(dict(id='maintenance:dispatch', source=observer, destination='H1、M1',
                                  recipients=list(ACTORS), sim_time=now,
                                  model_receipt=vision_receipt if tracked else start_receipt,
                                  text=f'发现 {self.incident_id} · 已核定 H1 入口和 Franka 抓取工位，等待 H1 复核'))

    def prepare_worksite(self, origin):
        self.origin = np.asarray(origin, dtype=float)
        self._mount_markings(lane_only=True)

    def _native_support(self, xyz):
        point = (*xyz[:2], xyz[2]+.15)
        hit = self.query.raycast_closest(point, (0.,0.,-1.), .3)
        return bool(hit.get('hit') and abs(hit['distance']-.15) <= .03)

    def affects(self, position, goal=None):
        if self.site is None:
            return True
        center = np.asarray(self.site.base[:2])
        start = np.asarray(position[:2])
        if goal is not None:
            segment = np.asarray(goal[:2])-start
            if segment @ segment > 1e-8:
                start = start + np.clip((center-start) @ segment/(segment @ segment),0.,1.)*segment
        return np.linalg.norm(center-start) < 5.

    def camera_pose(self, now):
        showcase = self.adapter.scenario.get('maintenance_showcase', {})
        eye = self.origin + showcase.get('eye_offset', [3.1, -5.1, 3.3])
        aim = self.origin + showcase.get('target_offset', [-.10, -.12, .58])
        t = float(np.clip((now-self.dispatched_at) / 1.8, 0., 1.))
        eased = t*t*(3.-2.*t)
        old_eye, old_aim = self.camera_before_dispatch
        if self.tracked_object and math.dist(old_aim[:2],aim[:2])>24.:
            old_eye = aim + [2.4,-8.,21.]
            old_aim = aim
        return ((1.-eased)*old_eye+eased*eye).tolist(), ((1.-eased)*old_aim+eased*aim).tolist()

    def _mount_markings(self, lane_only=False):
        from isaacsim.core.api.objects import VisualCuboid

        def mark(name, xy, size, color):
            VisualCuboid(ROOT + '/Markings/' + name, position=self.origin + [*xy, .019], size=1.,
                         scale=np.array([*size,.003]), color=np.array(color))

        yellow = [.94,.65,.18]
        green = [.13,.60,.38]
        if lane_only or not self.tracked_object:
            for index, y in enumerate((LANE_Y-.31, LANE_Y+.31)):
                mark('Lane' + str(index), (-.14, y), (3.85,.036), yellow)
        if lane_only:
            return
        mark('Hold', (CHECKPOINT_X+.24, LANE_Y), (.055,.59), yellow)
        mark('Exit', (EXIT_X, LANE_Y), (.060,.59), green)
        for index, direction in enumerate((-1,1)):
            mark('DropSide' + str(index), (self.drop[0],self.drop[1]+direction*.12), (.24,.024), green)
            mark('DropEnd' + str(index), (self.drop[0]+direction*.12,self.drop[1]), (.024,.24), green)

    def _mount(self):
        import carb
        import torch
        from isaacsim.core.utils.extensions import enable_extension
        from isaacsim.core.api.objects import DynamicCuboid
        from omni.physx import get_physx_scene_query_interface

        for extension in ('isaacsim.robot.policy.examples', 'isaacsim.robot.manipulators.examples'):
            enable_extension(extension)
        from isaacsim.robot.manipulators.examples.franka import Franka
        from isaacsim.robot.policy.examples.robots.h1 import H1FlatTerrainPolicy

        torch.set_num_threads(1)
        asset_root_name = os.environ.get('TASK2_MAINTENANCE_ASSETS')
        asset_root = Path(asset_root_name) if asset_root_name else None
        if asset_root and not (asset_root / '.prepared').is_file():
            raise RuntimeError('H1 / Franka asset cache is incomplete')
        self.query = get_physx_scene_query_interface()
        points = (self.entry[:2], (0.,0.), self.drop[:2], (EXIT_X,LANE_Y))
        for xy in points if self.tracked_object else (*points, PICKUP[:2]):
            if not self._native_support(self.origin + [*xy,0.]):
                raise RuntimeError(f'native surface not supported at maintenance position {xy}')
        settings = carb.settings.get_settings()
        default_root = settings.get(ASSET_SETTING)
        try:
            if asset_root:
                settings.set(ASSET_SETTING, str(asset_root.resolve()))
            self.arm = Franka(ROOT + '/M1', name='patrol_franka', position=self.origin.copy())
            self.humanoid = H1FlatTerrainPolicy(ROOT + '/H1', name='patrol_h1', position=self.origin + self.entry)
        finally:
            if asset_root:
                settings.set(ASSET_SETTING, default_root)
        if self.tracked_object:
            from isaacsim.core.prims import SingleRigidPrim
            if not self.adapter.stage.GetPrimAtPath(self.collider):
                raise RuntimeError('associated physical object is missing')
            self.body = SingleRigidPrim(self.collider, name='visually_associated_obstruction')
        else:
            self.body = DynamicCuboid(DEBRIS_PATH, name='patrol_obstruction', position=self.origin + PICKUP,
                                      size=.0515, color=np.array([1., .21, .07]), mass=.065)

    def _initialize(self):
        from isaacsim.robot.manipulators.examples.franka.controllers.pick_place_controller import PickPlaceController

        self.arm.initialize()
        self.body.initialize()
        self.arm.gripper.open()
        self.humanoid.initialize()
        self.humanoid.robot.set_joints_default_state(positions=self.humanoid.default_pos)
        self.humanoid.robot.set_joint_positions(self.humanoid.default_pos)
        self.controller = PickPlaceController(name='patrol_pick_place', gripper=self.arm.gripper,
                                              robot_articulation=self.arm,
                                              end_effector_initial_height=float(self.origin[2] + .3),
                                              events_dt=[.008, .0035, .02, .02, .022, .022, .004, .025, .008, .08])
        self.ready = True

    def _state(self):
        position, orientation = self.humanoid.robot.get_world_pose()
        local = position - self.origin
        debris = self.body.get_world_pose()[0] - self.origin
        tool = self.arm.end_effector.get_world_pose()[0] - self.origin
        self.highest_z = max(self.highest_z, float(debris[2]))
        return local, float(quaternion_matrix(orientation)[2, 2]), debris, tool

    def _scan(self):
        position, orientation = self.humanoid.robot.get_world_pose()
        if self.tracked_object:
            return self._scan_passage(position)
        yaw = yaw_from_quaternion(orientation)
        co, si = math.cos(yaw), math.sin(yaw)
        start = (float(position[0]) + .35*co + .18*si, float(position[1]) + .35*si - .18*co,
                 float(self.origin[2]) + .027)
        target = self.origin + PICKUP
        hits = []
        for offset in (-.18, -.09, 0., .09, .18):
            angle = math.atan2(target[1] + offset - start[1], target[0] - start[0])
            hit = self.query.raycast_closest(start, (math.cos(angle), math.sin(angle), 0.), 2.)
            if hit.get('hit'):
                hits.append({'collider': str(hit.get('rigidBody') or hit['collision']), 'range_m': float(hit['distance'])})
        return hits

    def _scan_passage(self, position):
        # Parallel beams cover the path H1 will walk. A widening fan from the
        # waiting line can leave that path and strike an adjacent workcell.
        x = float(position[0]+.35)
        y = float(self.origin[1]+LANE_Y)
        height = .018 if self.interaction_asset else .027
        z = float(self.origin[2]+height)
        distance = float(self.origin[0]+EXIT_X+.12-x)
        target_y = float(np.clip(self.report['position'][1],y-.07,y+.07))
        hits = []
        owner = ROOT+'/H1'
        for ray_y in (y-.18,y-.09,target_y,y+.09,y+.18):
            nearest = None

            def record(hit):
                nonlocal nearest
                collider = str(hit.rigid_body or hit.collision)
                if collider and collider!=owner and not collider.startswith(owner+'/'):
                    if nearest is None or hit.distance<nearest['range_m']:
                        nearest = dict(collider=collider,range_m=float(hit.distance),
                                       position=[hit.position.x,hit.position.y,hit.position.z])
                return True

            self.query.raycast_all((x,ray_y,z),(1.,0.,0.),distance,record)
            if nearest is not None:
                hits.append(nearest)
        return hits

    def _request(self, action, observation, now, tick, skill=None):
        if self.tracked_object:
            observation = dict(observation, incident_id=self.incident_id, collider=self.collider)
        self.action, self.action_started = action, now
        self.skill = skill
        self.future = self.pool.submit(self.agents.decide, action, observation, tick)

    def _receive(self, now, tick):
        if not self.future.done():
            return
        event = self.future.result()
        self.future = None
        self.rows[event['sender']] = event
        self.messages.append(dict(id='maintenance:' + event['action'], source=event['sender'],
                                  destination=event['recipient'], recipients=event['recipients'],
                                  sim_time=now, text=event['message'],
                                  model_receipt=event['receipt']))
        if self.skill:
            self.log.write(event='maintenance_skill_authorized', skill=self.skill, actor=event['sender'],
                           tick=tick, sim_time=now, action=self.action, receipt=event['receipt'])
        if self.action == 'begin_patrol':
            self.waypoint, self.phase = WAIT, 'approach'
        elif self.action == 'report_obstruction':
            self.h1_confirmed = True
            self.phase = 'pick_pending'
        elif self.action == 'remove_obstruction':
            self.phase = 'relocating'
        elif self.action == 'report_release':
            self.phase = 'verify'
        elif self.action == 'verify_lane':
            self.waypoint, self.phase = (EXIT_X + .12, LANE_Y), 'traversing'
        elif self.action == 'report_passage':
            self.phase = 'released'
            self.log.write(event='patrol_maintenance_released', sim_time=now, source='H1',
                           recipients=self.receivers, receipt=event['receipt'], evidence=event['evidence'],
                           incident_id=self.incident_id, collider=self.collider)
        elif self.action == CONTINUE_PATROL:
            self.patrol_phase = 'patrolling'
            self.patrol_progress_at = now
            self.waypoint = PATROL_CHECKPOINTS[self.patrol_index]
            self.log.write(event='h1_patrol_resumed', sim_time=now, actor='H1', receipt=event['receipt'],
                           checkpoints=[(self.origin[:2]+point).tolist() for point in PATROL_CHECKPOINTS])
        self.action_started = now

    def advance_patrol(self, now, tick, states):
        """Keep the humanoid on the corridor it already walked and verified."""
        if not self.complete or self.patrol_phase == 'failed':
            return
        try:
            self._advance_patrol(now, tick, states)
        except Exception as error:
            if self.future is not None:
                self.future.cancel()
                self.future = None
            self.patrol_phase = 'failed'
            self.patrol_error = f'{type(error).__name__}: {error}'
            self.log.write(event='h1_patrol_stopped', sim_time=now, actor='H1', reason=self.patrol_error)

    def set_patrol_paused(self, paused, now):
        self.patrol_phase = 'operator_paused' if paused else 'patrolling'
        self.patrol_best_distance = math.inf
        self.patrol_progress_at = now

    def _advance_patrol(self, now, tick, states):
        local, upright, _, _ = self._state()
        if local[2] < .70 or upright < .68:
            raise RuntimeError('H1 lost upright support during continued patrol')
        if self.patrol_phase == 'operator_paused':
            return
        if self.patrol_phase == 'standby':
            self.patrol_phase = 'awaiting_agent'
            self._request(CONTINUE_PATROL, {
                'position_m': local.tolist(), 'upright': upright, 'lane_cleared': True,
                'supported_checkpoints_m': PATROL_CHECKPOINTS,
            }, now, tick, 'repeat_cleared_lane_patrol')
            return
        if self.future is not None:
            self._receive(now, tick)
            return
        position = self.origin[:2]+local[:2]
        goal = self.origin[:2]+self.waypoint
        direction = goal-position
        distance = float(np.linalg.norm(direction))
        if distance < .13:
            self.patrol_visits += 1
            self.log.write(event='h1_patrol_checkpoint', sim_time=now, actor='H1',
                           checkpoint=self.patrol_index+1, visits=self.patrol_visits, position=position.tolist())
            self.patrol_index = 1-self.patrol_index
            self.waypoint = PATROL_CHECKPOINTS[self.patrol_index]
            self.patrol_best_distance = math.inf
            self.patrol_progress_at = now
            self.patrol_phase = 'patrolling'
            return
        ahead = position+direction*min(1.,1.2/distance)
        self.patrol_phase = 'yielding' if any(
            s['kind']=='ground' and self._near_segment(s['position'][:2],position,ahead,.72)
            for s in states.values()
        ) else 'patrolling'
        if self.patrol_phase=='yielding' or distance < self.patrol_best_distance-.08:
            self.patrol_best_distance=distance
            self.patrol_progress_at=now
        elif self.patrol_progress_at is not None and now-self.patrol_progress_at>35.:
            raise RuntimeError('H1 cannot approach the supported patrol checkpoint')

    @staticmethod
    def _near_segment(point, start, end, clearance):
        offset=np.asarray(point)-start
        segment=end-start
        fraction=np.clip(float(offset@segment)/float(segment@segment),0.,1.)
        return np.linalg.norm(offset-fraction*segment)<clearance

    def advance(self, now, tick):
        if self.phase in ('standby', 'released', 'failed'):
            return
        try:
            self._advance(now, tick)
        except Exception as error:
            self._fail(now, error)

    def _fail(self, now, error):
        self.phase = 'failed'
        self.error = f'{type(error).__name__}: {error}'
        self.log.write(event='patrol_maintenance_failed', sim_time=now, error=self.error)

    def _advance(self, now, tick):
        if self.phase == 'dispatching':
            if not self.markings_ready:
                self._mount_markings()
                self.markings_ready = True
            if now - self.dispatched_at < STAGING_SECONDS:
                return
            use_precision_physics = getattr(self.adapter, 'use_precision_physics', None)
            if use_precision_physics and use_precision_physics():
                self.log.write(event='maintenance_precision_physics', sim_time=now, physics_hz=120)
            self._mount()
            self.phase = 'deploying'
            self.deployed_at = now
            self.log.write(event='patrol_maintenance_spawned', sim_time=now, actors=list(ACTORS),
                           stage=self.adapter.stage.GetRootLayer().identifier, prims=[ROOT + '/' + a for a in ACTORS],
                           deployment=self.snapshot()['deployment_anchors'])
            return
        if self.phase == 'deploying':
            self._initialize()
            self.phase = 'starting'
            self.action_started = now
            return
        if self.future is not None:
            self._receive(now, tick)
            return
        local, upright, debris, tool = self._state()
        if now - self.action_started > 30.:
            raise RuntimeError('maintenance physical evidence deadline: ' + self.phase)
        if local[2] < .70 or upright < .68:
            raise RuntimeError('H1 lost upright road support')
        if self.phase in ('starting', 'approach', 'pick_pending', 'relocating', 'verify') and local[0] > CHECKPOINT_X + .32:
            raise RuntimeError('H1 crossed the hold line before clearance')
        if self.phase == 'starting':
            self._request('begin_patrol', {'position_m': local.tolist(), 'upright': upright, 'wait_position_m': WAIT,
                          'wait_line_loaded': True, 'start_zone_clear': True}, now, tick, 'walk_to_checkpoint')
        elif self.phase == 'approach' and math.dist(local[:2], WAIT) < .12:
            hits = [hit for hit in self._scan() if hit['collider'] == self.collider or
                    hit['collider'].startswith(self.collider+'/')]
            if hits:
                self._request('report_obstruction', {'own_lane_obstruction_hits': hits, 'range_m': min(h['range_m'] for h in hits),
                              'incident_id': self.incident_id,
                              'waiting_at_checkpoint': True, 'position_m': local.tolist()}, now, tick)
        elif self.phase == 'pick_pending':
            opening = float(sum(self.arm.gripper.get_joint_positions()))
            moved = self.tracked_object and math.dist(self.origin + debris, self.report['position']) > .12
            if not self.h1_confirmed or moved or opening < .06 or math.dist(debris, self.drop) <= .085:
                raise RuntimeError('Franka pick preconditions failed')
            self.pick = debris.copy()
            self.highest_z = float(debris[2])
            observation = dict(gripper_opening_m=opening,gripper_available=True,
                               incident_id=self.incident_id,confirmed_collider=self.collider,
                               drop_zone_available=True,target_m=self.pick.tolist(),drop_zone_m=self.drop)
            if self.tracked_object:
                base, _ = self.arm.get_world_pose()
                if math.dist(base,self.site.base)>.06:
                    raise RuntimeError('Franka is outside its validated pick worksite')
                handoff = self.rows['H1']
                observation.update(worksite_position_world_m=base.tolist(),deployment_position_verified=True,
                                   h1_pick_authorization=dict(action=handoff['action'],permission='grasp_and_remove',
                                                              incident_id=self.incident_id,collider=self.collider,
                                                              response_id=handoff['receipt']['response_id']))
            self._request('remove_obstruction',observation,now,tick,'pick_and_place')
        elif self.phase == 'relocating':
            opening = float(sum(self.arm.gripper.get_joint_positions()))
            if (not self.grasp_verified and debris[2]-self.pick[2]>=.12
                    and .015 <= opening <= .068 and math.dist(tool,debris)<.16):
                self.grasp_verified = True
                self.log.write(event='patrol_grasp_verified', sim_time=now, incident_id=self.incident_id,
                               collider=self.collider, gripper_opening_m=opening, lift_m=float(debris[2]-self.pick[2]))
            clear = (self.controller.is_done() and tool[1] > LANE_Y + .29 and tool[2] > .19
                     and opening >= .06)
            speed = float(np.linalg.norm(self.body.get_linear_velocity()))
            if clear and (self.grasp_verified or not self.tracked_object) and placement_verified(
                    debris,speed,self.highest_z,self.pick[2],self.drop):
                if self.settled_since is None:
                    self.settled_since = now
                if now - self.settled_since >= .5:
                    self._request('report_release', {'initial_m': self.pick.tolist(), 'released_m': debris.tolist(),
                                  'initial_world_m': (self.origin+self.pick).tolist(),
                                  'released_world_m': (self.origin+debris).tolist(),
                                  'recovery_world_m': (self.origin+self.drop).tolist(), 'release_speed_m_s': speed,
                                  'lift_m': float(self.highest_z - self.pick[2]), 'settled_s': now-self.settled_since,
                                  'grasp_verified': self.grasp_verified,
                                  'reached_drop_zone': True, 'gripper_out_of_lane': True}, now, tick)
            else:
                self.settled_since = None
        elif self.phase == 'verify':
            hits = self._scan()
            self.log.write(event='patrol_maintenance_rescan', sim_time=now, hits=hits)
            if hits:
                raise RuntimeError('H1 still measures obstruction after the mechanical clearance')
            self._request('verify_lane', {'range_hits': hits, 'ray_count': 5}, now, tick, 'walk_through_cleared_lane')
        elif self.phase == 'traversing' and local[0] >= EXIT_X:
            self.waypoint = local[:2].copy()
            self._request('report_passage', {'position_m': local.tolist(), 'upright': upright,
                          'upright_threshold': .68, 'exit_line_x_m': EXIT_X}, now, tick)

    def control(self, dt):
        if not self.ready:
            return
        position, orientation = self.humanoid.robot.get_world_pose()
        yaw = yaw_from_quaternion(orientation)
        delta = np.asarray(self.waypoint) + self.origin[:2] - position[:2]
        if self.patrol_phase == 'patrolling':
            heading=math.atan2(delta[1],delta[0])
            heading_error=math.atan2(math.sin(heading-yaw),math.cos(heading-yaw))
            speed=min(.38,.9*float(np.linalg.norm(delta))) if abs(heading_error)<.28 else 0.
            command=np.array([speed,0.,np.clip(1.7*heading_error,-.58,.58)])
        elif self.patrol_phase in ('yielding','failed','operator_paused'):
            command=np.zeros(3)
        else:
            vx, vy = np.clip(1.5 * delta, (-.30, -.43), (.68, .43))
            heading = float(np.clip(1.6 * delta[1], -.38, .38)) if delta[0] > .19 else 0.
            co, si = math.cos(yaw), math.sin(yaw)
            command=np.array([co*vx+si*vy, -si*vx+co*vy, np.clip(2.2*(heading-yaw), -.65, .65)])
        self.humanoid.forward(dt,command)
        if self.phase == 'relocating' and not self.controller.is_done():
            self.pick_ticks += 1
            if self.pick_ticks % 2 == 0:
                self.arm.apply_action(self.controller.forward(
                    picking_position=self.origin + self.pick, placing_position=self.origin + self.drop,
                    end_effector_offset=np.array([0., 0., .016]), current_joint_positions=self.arm.get_joint_positions(),
                ))

    def physical_states(self):
        if not self.ready:
            return {}
        result = {}
        for actor, kind, robot in (('H1', 'humanoid', self.humanoid.robot), ('M1', 'manipulator', self.arm)):
            position, orientation = robot.get_world_pose()
            result[actor] = dict(id=actor, kind=kind, position=position.tolist(), orientation=orientation.tolist(),
                                 yaw=yaw_from_quaternion(orientation), velocity=robot.get_linear_velocity().tolist())
        return result

    def enrich(self, public, now):
        public['frame']['cooperation_mission']['maintenance'] = self.snapshot()
        if self.messages:
            maintenance_msgs=self.messages[-24:]
            recent_patrol=public['communications'][-(60-len(maintenance_msgs)):]
            public['communications'] = sorted([*recent_patrol, *maintenance_msgs], key=lambda row: row['sim_time'])
            public['decision_count'] += len(self.messages) - 1
        if not self.ready:
            return
        public['frame']['agents'].update(self.physical_states())
        for actor, label in ACTORS.items():
            event = self.rows.get(actor)
            waiting = self.future is not None and self.agents.actions[self.action][0] == actor
            task = {'task_id': 'C1', 'incident_id': self.incident_id, 'mission': self.incident_id+' 通道复核与清障',
                    'instruction': '步行到等待线、扫描并复核通行。' if actor == 'H1' else '按 H1 障碍报告执行抓取与搬离。',
                    'waypoint': self.snapshot()['deployment_anchors'][actor]}
            decision = {'explanation': event['message'], 'sim_time': event['tick']/30,
                        'model_receipt': event['receipt']} if event else None
            action = {'skill': event['action'] if event else 'deployment',
                      'status': 'failed' if self.error else 'succeeded' if self.complete else 'running',
                      'args': {'object_id': self.incident_id}, 'reason': label}
            if actor=='H1' and self.patrol_phase!='standby':
                target=(self.origin[:2]+self.waypoint).tolist()
                task={'task_id':'H1-R','mission':'清障后通道巡检','instruction':'在已验证的两个巡检点之间循环，遇邻车让行。','waypoint':target}
                action={'skill':CONTINUE_PATROL,'args':{'target':target},
                        'status':'failed' if self.patrol_error else 'running',
                        'reason':self.patrol_error or self.patrol_phase}
            public['actors'][actor] = dict(task=task, received=True, received_at=self.dispatched_at, pending=waiting,
                                           decision=decision, action=action)
            public['tasks'][actor] = task
            public['frame']['actions'][actor] = action

    def snapshot(self):
        anchors = ({'H1': (self.origin + [*self.entry[:2], .035]).tolist(),
                    'M1': self.origin.tolist()} if self.dispatched_at is not None else {})
        return dict(phase=self.phase, report=self.report, dispatched_at=self.dispatched_at, deployed_at=self.deployed_at,
                    worksite=self.origin.tolist() if self.origin is not None else None,
                    deployment_anchors=anchors, dynamic_site=self.site is not None,
                    drop_world=(self.origin+self.drop).tolist() if anchors else None,
                    h1_confirmed=self.h1_confirmed, grasp_verified=self.grasp_verified,
                    lift_m=max(0., self.highest_z - float(self.pick[2])) if self.pick is not None else 0.,
                    active_actors=list(ACTORS) if self.ready else [], error=self.error,
                    continuing_patrol=dict(phase=self.patrol_phase, visits=self.patrol_visits,
                                           checkpoint=self.patrol_index+1, error=self.patrol_error))

    def close(self):
        if self.pool is not None:
            self.pool.shutdown(wait=True, cancel_futures=True)
        if self.adapter.stage.GetPrimAtPath(ROOT):
            self.adapter.stage.RemovePrim(ROOT)
