"""One scene_002 mission with evidence-bound air, ground and maintenance handoffs."""

from collections import deque
import math

import numpy as np

from closed_loop_v8.cooperation import ContainmentJudge, formation_goal
from closed_loop_v8.geometry import camera_quaternion, yaw_from_quaternion
from closed_loop_v8.joint_mobile import AIR_STARTS, GROUND_STARTS, SUPPORT_GOALS, JointMobileFleet
from closed_loop_v8.maintenance import ACTIONS, DEBRIS, LANE_Y, POLICY, MaintenanceAgents
from tools_v8.run_maintenance_live import DT, H1_START, MaintenanceCell


PAYLOAD = '/World/JointPayload'
ARENA = np.array([1.57, -1.43])
RADIUS = 1.03
CAR_WAIT = (-1.12, -1.04)
H1_SAFE = (1.80, .21)
MEMBERS = {'tracker': 'U1', 'blocker_0': 'G2', 'blocker_1': 'G1', 'blocker_2': 'G3'}
SUPPORT = tuple(SUPPORT_GOALS)
LEAD_ROUTE = ((-.65, -.66), (.96, -.60), tuple(formation_goal(ARENA, 'blocker_1', RADIUS)))


def lead_route_clearance(position):
    point = np.asarray(position[:2])
    distances = []
    for start, end in zip((CAR_WAIT, *LEAD_ROUTE), LEAD_ROUTE):
        edge = np.subtract(end, start)
        fraction = np.clip(np.dot(point - start, edge) / np.dot(edge, edge), 0., 1.)
        distances.append(np.linalg.norm(point - (start + edge * fraction)))
    return float(min(distances))


def joint_agents(mode, settings, log):
    actions = dict(ACTIONS, **{
        'hold_for_clearance_request': ('H1', '在待命点保持平衡并等待头车的实测堵塞请求。'),
        'search_for_payload': ('U1', '执行低空搜索并测量移动载荷。'),
        'share_target_lock': ('U1', '保持原生探测并将移动载荷的锁定信息交给头车。'),
        'approach_blocked_lane': ('G1', '按空中报告接近观察位并扫描通道，停在线外。'),
        'report_blocked_lane': ('G1', '将本机测得的障碍报告交给 H1 并保持等待。'),
        'clear_vehicle_lane': ('H1', '通行已复核后移入安全等待区，为小车让出车道。'),
        'confirm_vehicle_lane_clear': ('H1', '向三辆围控车确认本机已经在车道外的安全等待区。'),
        'renew_target_lock': ('U1', '用自己的最新测距向地面车续报移动载荷锁定。'),
        'resume_ground_entry': ('G1', '接到 H1 通行验收后驶过原阻塞区并进入围控位。'),
        'join_northeast_team': ('G2', '接到通行验收后从北侧前往自己的围控位。'),
        'join_south_team': ('G3', '接到通行验收后从南侧前往自己的围控位。'),
    })
    policy = dict(POLICY, **{
        'hold_for_clearance_request': '自身站姿已建立即可在原位待命。收到堵塞报告前无须进通道。',
        'search_for_payload': '搜索区已分配，先飞行搜索；本轮无需目标位置或同伴报告。',
        'share_target_lock': '本机持续得到原生载荷测距回波即可以报告锁定。',
        'approach_blocked_lane': '收到 U1 的 share_target_lock 且本机观察位可达即可前往；此授权仅到观察位。',
        'report_blocked_lane': '自身测距命中障碍且前进速度低时应报告给 H1，并等待其通行确认。',
        'begin_patrol': '收到 G1 的 report_blocked_lane 且等待线已加载时，开始到等待线复核。',
        'clear_vehicle_lane': '本人刚刚通过清障段且安全等待区已标定，可以步行让出车道。',
        'confirm_vehicle_lane_clear': '已测得本机处于等待范围，且到头车扫掠路径的实际距离超过 0.74 米，即可报告已到安全区域。',
        'renew_target_lock': '当前原生测距仍在有效时限内即可续报锁定。',
        'resume_ground_entry': 'H1 的 confirm_vehicle_lane_clear 是已到达安全等待区的确认。收到该确认和通行报告，自身复扫通行带无障碍且 U1 锁定有效时即可通过。',
        'join_northeast_team': '收到 H1 已到达安全区确认且自己有围控位置时，可前往北侧围控位。',
        'join_south_team': '收到 H1 已到达安全区确认且自己有围控位置时，可前往南侧围控位。',
    })
    routes = {
        'hold_for_clearance_request': ('G1',), 'search_for_payload': ('G1',),
        'share_target_lock': ('G1', 'G2', 'G3'), 'approach_blocked_lane': ('H1',),
        'report_blocked_lane': ('H1', 'M1'), 'report_passage': ('G1', 'G2', 'G3'),
        'clear_vehicle_lane': ('G1',), 'confirm_vehicle_lane_clear': ('G1', 'G2', 'G3'),
        'renew_target_lock': ('G1', 'G2', 'G3'), 'resume_ground_entry': ('U1', 'G2', 'G3'),
        'join_northeast_team': ('G1', 'U1'), 'join_south_team': ('G1', 'U1'),
    }
    for actor in SUPPORT:
        action = 'scan_sector_' + actor
        actions[action] = (actor, '在分配的辅助区域巡查并保持本机站位。')
        policy[action] = '观测中的 assigned_sector 是本机已分配的巡区，approved_path_m 给出了完整的起止点。路径经验证即可执行，无需等待其他机器人。'
        routes[action] = ('U1' if actor.startswith('U') else 'G1',)
    return MaintenanceAgents(mode, settings, log, actions=actions, policies=policy, destinations=routes)


class JointFactoryCell(MaintenanceCell):
    def __init__(self, *args):
        super().__init__(*args)
        self.recent = deque(maxlen=36)

    def mount_additions(self, stage):
        from isaacsim.core.api.materials import PhysicsMaterial
        from isaacsim.core.api.objects import DynamicCuboid
        from isaacsim.core.prims import RigidPrim
        from isaacsim.sensors.camera import Camera
        from pxr import PhysxSchema

        self.scene.update(mission='joint_factory', label='scene_002 · 空地搜寻、清障与围控')
        self.fleet = JointMobileFleet(stage, self.world)
        material = PhysicsMaterial('/World/PayloadMaterial', static_friction=0., dynamic_friction=0.,
                                   restitution=0.)
        PhysxSchema.PhysxMaterialAPI.Apply(stage.GetPrimAtPath('/World/PayloadMaterial')).CreateFrictionCombineModeAttr('multiply')
        self.cargo = self.world.scene.add(DynamicCuboid(
            PAYLOAD, name='joint_payload', position=np.r_[ARENA, .183], size=.36,
            color=np.array([.95, .16, .12]), mass=.55, physics_material=material,
        ))
        self.cargo_drive = self.world.scene.add(RigidPrim(prim_paths_expr=PAYLOAD, name='payload_drive'))
        self.drone_view = Camera('/World/Cameras/JointDrone', resolution=(512, 288))

    def initialize_additions(self):
        self.fleet.initialize()
        self.track_active = False
        self.track = None
        self.track_samples = 0
        self.track_peak_age = 0.
        self.release_tick = None
        self.lead_before_release_x = -math.inf
        self.formation = None
        self.actions_by_robot = {}
        self.drone_view.initialize()
        self.drone_view.set_focal_length(1.5)
        self.drone_view.set_clipping_range(.03, 140.)

    def say(self, phase, action, observation, skill=None):
        super().say(phase, action, observation, skill)
        actor = self.agents.actions[action][0]
        self.actions_by_robot[actor] = action

    def state(self):
        result = super().state()
        lead = self.fleet.position('G1')
        result['joint'] = {
            'actors': dict(self.actions_by_robot),
            'tracker_samples': self.track_samples, 'tracked': self.track_active and self.track_fresh(),
            'gate_released': self.release_tick is not None, 'lead_x_m': float(lead[0]),
            'enclosed': bool(self.formation and self.formation['enclosed']),
            'hold_s': self.formation['hold_seconds'] if self.formation else 0.,
        }
        return result

    def update_camera(self):
        sensor = np.asarray(self.fleet.position('U1')) - [0., 0., .048]
        self.drone_view.set_world_pose(position=sensor, camera_axes='usd',
                                       orientation=camera_quaternion(sensor, sensor - [0., 0., 2.], up=(1, 0, 0)))
        if getattr(self, 'phase', '') in ('patrol_pending', 'approach', 'obstruction_report', 'clearance_pending', 'relocating',
                                          'release_report', 'passage_pending', 'traversing'):
            return super().update_camera()
        eye = np.array([5.8, -8.8, 6.8])
        look = (.25, -.35, 1.42)
        self.view.set_world_pose(position=eye, orientation=camera_quaternion(eye, look), camera_axes='usd')

    def camera_frames(self):
        rgba = np.asarray(self.drone_view.get_rgba())
        if rgba.ndim != 3 or rgba.shape[2] < 3 or rgba[:, :, :3].mean() < 1.:
            return {}
        return {'U1': rgba[:, :, :3].astype(np.uint8)}

    def track_fresh(self):
        return self.track is not None and (self.frame - self.track['tick']) * DT <= .65

    def scan_payload(self):
        p = self.fleet.position('U1')
        hits = []
        for dx in np.linspace(-.42, .42, 7):
            for dy in np.linspace(-.42, .42, 7):
                hit = self.query.raycast_closest(
                    (float(p[0] + dx), float(p[1] + dy), float(p[2] - .045)), (0., 0., -1.), 6.,
                )
                if hit.get('hit') and str(hit['collision']).startswith(PAYLOAD):
                    hits.append(hit['position'])
        if hits:
            estimate = np.mean(hits, axis=0)
            self.track = {'target_id': 'T1 移动载荷', 'position_m': estimate.tolist(), 'tick': self.frame, 'observer': 'U1',
                          'ray_hits': len(hits), 'collider': PAYLOAD, 'source': 'native PhysX range'}
            self.track_samples += 1
            if self.track_active:
                self.fleet.set_goal('U1', [*estimate[:2], 2.55])
            if self.frame % 100 == 0:
                self.agents.log.write(event='joint_track_sample', **self.track)

    def step(self, waypoint, pick_target=None):
        if self.frame % 20 == 0:
            self.scan_payload()
        if self.track_active:
            age = (self.frame - self.track['tick']) * DT
            self.track_peak_age = max(self.track_peak_age, age)
            if not self.track_fresh():
                raise RuntimeError('U1 lost native tracking during the dependent ground mission')
        if self.release_tick is None:
            lead_x = float(self.fleet.position('G1')[0])
            self.lead_before_release_x = max(self.lead_before_release_x, lead_x)
            if lead_x > -.68:
                raise RuntimeError('G1 crossed the closure guard before H1 released the road')
        elif math.dist(self.fleet.position('G1')[:2], self.humanoid.robot.get_world_pose()[0][:2]) < .64:
            raise RuntimeError('G1 and H1 did not maintain the required operating separation')
        t = self.frame * DT
        target_xy = ARENA + .17 * np.array([math.cos(.40*t), math.sin(.40*t)])
        cargo_xy = self.cargo.get_world_pose()[0][:2]
        velocity = self.cargo.get_linear_velocity()[:2]
        force = np.r_[np.clip(12. * (target_xy - cargo_xy) - 3.5 * velocity, -.8, .8), 0.]
        self.cargo_drive.apply_forces_and_torques_at_pos(forces=force.astype(np.float32)[None], is_global=True)
        self.fleet.control(DT)
        return super().step(waypoint, pick_target)

    def advance_until(self, condition, seconds, failure, h1=H1_START[:2]):
        for _ in range(round(seconds / DT)):
            if condition():
                return
            self.step(h1)
        raise RuntimeError(failure)

    def scan_closed_lane(self):
        p, quat = self.fleet.robots['G1'].get_world_pose()
        yaw = yaw_from_quaternion(quat)
        origin = (float(p[0] + .34*math.cos(yaw)), float(p[1] + .34*math.sin(yaw)), .028)
        for angle in np.linspace(yaw - .5, yaw + .78, 93):
            hit = self.query.raycast_closest(origin, (math.cos(angle), math.sin(angle), 0.), 1.85)
            if (hit.get('hit') and str(hit['collision']).startswith(DEBRIS)
                    and abs(hit['position'][1] - LANE_Y) <= .24):
                return {'range_m': float(hit['distance']), 'native_collider': str(hit['collision']),
                        'position_m': p.tolist(), 'wait_line_stopped': True}
        return None

    def before_patrol(self):
        self.say('aerial_search', 'hold_for_clearance_request', {'upright': self.state()['h1_upright']},
                 skill='hold_outside_lane')
        self.say('aerial_search', 'search_for_payload', {'own_position_m': self.fleet.position('U1').tolist(),
                                                        'assigned_search_strip': True}, skill='search_air_strip')
        self.fleet.set_goal('U1', [1.62, -1.38, 2.55])
        for actor in SUPPORT:
            local = self.fleet.position(actor).tolist()
            goal = SUPPORT_GOALS[actor]
            kind = '空中' if actor in AIR_STARTS else '地面'
            self.say('aerial_search', 'scan_sector_' + actor, {
                'assigned_sector': {'id': f'scene_002-{actor}', 'type': f'清障区{kind}辅助巡区'},
                'own_position_m': local, 'approved_path_m': [local[:len(goal)], goal],
                'path_verified': True,
            }, skill='patrol_air_support' if actor in AIR_STARTS else 'patrol_support_strip')
            self.fleet.set_goal(actor, goal)
        self.advance_until(lambda: self.track_samples >= 8 and self.track_fresh(), 16.,
                           'U1 did not find the moving payload in its assigned sector')
        self.say('target_locked', 'share_target_lock', {
            **self.track, 'continuous_native_samples': self.track_samples, 'lock_fresh': True,
        }, skill='maintain_native_track')
        self.track_active = True
        self.say('ground_approach', 'approach_blocked_lane', {
            'own_position_m': self.fleet.position('G1').tolist(),
            'safe_observation_point_m': CAR_WAIT, 'movement_limit': '只到闸门前观察位',
        },
                 skill='move_to_gate_observation')
        self.fleet.set_goal('G1', CAR_WAIT)
        def lead_stopped():
            return (self.fleet.reached('G1', .15)
                    and np.linalg.norm(self.fleet.robots['G1'].get_linear_velocity()[:2]) < .06)
        self.advance_until(lead_stopped, 15., 'G1 did not stop at the observation point')
        detection = self.scan_closed_lane()
        if not detection:
            raise RuntimeError('G1 did not physically detect the obstruction from the approach')
        self.say('road_blocked', 'report_blocked_lane', detection, skill='wait_for_h1_release')

    def after_passage(self):
        self.say('human_yielding', 'clear_vehicle_lane', {'safe_waiting_position_m': H1_SAFE,
                                                         'h1_position_m': self.state()['h1_position_m']},
                 skill='step_out_of_vehicle_lane')
        def human_clear():
            position = self.state()['h1_position_m']
            return position[0] > 1.66 and lead_route_clearance(position) > .74
        self.advance_until(human_clear, 10., 'H1 did not reach the vehicle bypass pocket', h1=H1_SAFE)
        human_pose = self.state()['h1_position_m']
        clearance = lead_route_clearance(human_pose)
        self.say('human_clear', 'confirm_vehicle_lane_clear', {
            'own_position_m': human_pose, 'own_in_safe_waiting_zone': True,
            'swept_path_clearance_m': clearance, 'required_clearance_m': .74,
        })
        self.say('human_clear', 'renew_target_lock', {
            **self.track, 'tracking_age_s': (self.frame - self.track['tick']) * DT, 'lock_fresh': self.track_fresh(),
        })
        if self.scan_closed_lane() is not None:
            raise RuntimeError('G1 still measures debris inside the original lane')
        self.say('ground_release', 'resume_ground_entry', {
            'h1_confirmed_safe_waiting_zone': True, 'h1_route_clearance_m': clearance,
            'own_position_m': self.fleet.position('G1').tolist(), 'own_rescan_lane_hits': [],
            'u1_lock_fresh': self.track_fresh(),
        },
                 skill='pass_cleared_obstruction')
        self.release_tick = self.frame
        self.agents.log.write(event='joint_gate_open', tick=self.frame, released_by='H1',
                              obstruction_clear=True, lead_position_m=self.fleet.position('G1').tolist())
        for action, actor in [('join_northeast_team', 'G2'), ('join_south_team', 'G3')]:
            role = next(role for role, member in MEMBERS.items() if member == actor)
            goal = formation_goal(ARENA, role, RADIUS)
            self.say('forming', action, {'own_formation_goal_m': goal, 'gate_released_tick': self.release_tick},
                     skill='take_independent_formation_position')
            self.fleet.set_goal(actor, goal)
        self.set_phase('forming')
        for point in LEAD_ROUTE:
            self.fleet.set_goal('G1', point)
            self.advance_until(lambda: self.fleet.reached('G1', .14), 13.,
                               'G1 did not pass through the cleared lane', h1=H1_SAFE)
        self.agents.log.write(event='joint_gate_crossed', tick=self.frame, actor='G1',
                              position_m=self.fleet.position('G1').tolist())
        judge = ContainmentJudge({'radius': RADIUS, 'hold_seconds': 10., 'position_tolerance': .38,
                                  'max_target_age': .65, 'minimum_target_displacement': .12})
        proposal = {'id': 'scene002-clearance-and-containment', 'members': MEMBERS}
        self.set_phase('holding')
        for _ in range(round(26. / DT)):
            self.step(H1_SAFE)
            now = self.frame * DT
            views = {actor: {'phase': 'running', 'proposal': proposal, 'tracker_age': now-self.track['tick']*DT}
                     for actor in MEMBERS.values()}
            states = {actor: {'position': self.fleet.position(actor).tolist()} for actor in MEMBERS.values()}
            self.formation = judge.update(now, states, self.cargo.get_world_pose()[0], views)
            if self.formation['complete']:
                self.agents.log.write(event='joint_containment_complete', tick=self.frame, **self.formation)
                return
        raise RuntimeError('three ground robots did not sustain native containment after the road release')

    def run(self):
        summary = super().run()
        summary.update(joint={
            'actor_ids': sorted([*self.fleet.robots, 'H1', 'M1']), 'members': MEMBERS,
            'tracking_samples': self.track_samples, 'peak_track_age_s': self.track_peak_age,
            'lead_max_x_before_release_m': self.lead_before_release_x, 'release_tick': self.release_tick,
            'formation': self.formation,
        })
        return summary
