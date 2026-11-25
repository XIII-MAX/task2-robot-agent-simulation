"""Operator handoff for one robot in a running cooperative patrol."""

import math
import re
import unicodedata
from uuid import uuid4


class PatrolCommands:
    def __init__(self, run_id, actors, adapter, vision, pending, log, maintenance=None):
        self.run_id = run_id
        self.actors = actors
        self.adapter = adapter
        self.vision = vision
        self.pending = pending
        self.log = log
        self.maintenance = maintenance
        self.orders = {}
        self.invalidated = set()

    def unavailable(self, robot):
        if robot == 'M1':
            return 'Franka 按清障联锁执行抓取，可查看任务和定位。'
        if robot == 'H1' and self.maintenance:
            if self.maintenance.patrol_phase in ('patrolling', 'yielding', 'operator_paused'):
                return ''
            return 'H1 完成复检并加入巡检后可单独暂停和恢复。'
        actor = self.actors.get(robot)
        if actor is None or not actor.search:
            return '该机器人由清障流程调度。'
        if not actor.started or actor.search.own is None:
            return '该机器人尚未开始巡检。'
        if self.vision and robot == self.vision.scout and not self.vision.passed:
            return '该机器人正在负责通道视觉巡检，请等待复验结束。'
        pair = actor.search.pair
        if pair and self.actors[pair['air']].search.partner_report is None:
            return '该机器人尚未完成本组空地交接。'
        return ''

    def dispatch(self, body, now):
        if not isinstance(body, dict) or body.get('run_id') != self.run_id:
            raise ValueError('任务已切换，请重新打开命令面板。')
        robot, action = body.get('actor'), body.get('action')
        if not isinstance(robot, str) or (robot not in self.actors and robot not in ('H1', 'M1')):
            raise ValueError('该机器人不支持单机巡检指令。')
        if action == 'text':
            action, argument = parse_instruction(body.get('instruction'))
            body = dict(body, sector=argument if action == 'visit' else None)
        else:
            argument = None
        if action not in ('pause', 'resume', 'visit', 'altitude'):
            raise ValueError('无效的单机指令。')
        reason = self.unavailable(robot)
        if reason:
            raise ValueError(reason)
        if action == 'resume' and not self.active(robot):
            raise ValueError('该机器人已处于自主巡检模式。')
        if robot == 'H1':
            if action not in ('pause', 'resume'):
                raise ValueError('H1 仅支持暂停或恢复已验证通道的巡检。')
            self.maintenance.set_patrol_paused(action == 'pause', now)
            return self._record(robot, action, 'paused' if action == 'pause' else 'resumed', now)
        search = self.actors[robot].search
        sector = body.get('sector')
        target = None
        if action == 'visit':
            if not isinstance(sector, str):
                raise ValueError('请选择巡检分区。')
            self._check_sector(robot, search, sector, now)
        elif sector is not None:
            raise ValueError('暂停和恢复无需指定分区。')
        if action == 'altitude':
            target = self._altitude_target(robot, search, argument)

        status = {'pause': 'paused', 'resume': 'resumed', 'visit': 'queued', 'altitude': 'queued'}[action]
        if robot in self.pending:
            self.invalidated.add(self.pending[robot])
        search.goal = None
        self.adapter.stop(robot)
        order = self._record(robot, action, status, now, sector, target)
        if action == 'visit':
            search.claim_sector(sector, {'owner': robot, 'source': 'operator',
                                         'command_id': order['id']}, now)
        if target:
            search.cruise_altitude = target[2]
        return order

    def _record(self, robot, action, status, now, sector=None, target=None):
        order = dict(id=uuid4().hex, actor=robot, action=action, status=status,
                     sector=sector, issued_at=now, source='operator')
        if target is not None:
            order['target'] = target
        self.orders[robot] = order
        self.log.write(event='operator_patrol_command', sim_time=now, **order)
        return dict(order)

    def _altitude_target(self, robot, search, delta):
        band = self.adapter.scenario.get('aerial_flight_band')
        if delta is None or search.kind != 'aerial' or not band:
            raise ValueError('当前机器人或场景没有可用的飞行高度范围。')
        x, y, z = self.adapter.state(robot)['position']
        surface = self.adapter.surface_map
        if not surface.aerial_is_safe((x, y)):
            raise ValueError('当前位置不具备安全调高条件。')
        floor = max(band[0] + .25, surface.z((x, y), reference=True, kind='aerial') + .8)
        ceiling = band[1] - .25
        goal = min(ceiling, max(floor, z + delta))
        if floor > ceiling or (goal - z) * delta <= 0 or abs(goal - z) < .12:
            raise ValueError('已接近本场景的安全高度边界。')
        return [x, y, goal]

    def _check_sector(self, robot, search, sector_id, now):
        sector = search.sectors.get(sector_id)
        if (not sector or sector['kind'] != search.kind or sector.get('patrol_pair')
                or robot not in sector.get('eligible_actors', [robot])):
            raise ValueError('该分区不属于此机器人的巡检范围。')
        lease = search.leases.get(sector_id)
        if lease and lease['owner'] != robot and lease['expires_at'] > now:
            raise ValueError('该分区已被其他机器人认领。')
        try:
            self.adapter.surface_map.plan(search.own['position'][:2], sector['position'],
                                          kind=search.kind, actor=robot)
        except ValueError as error:
            raise ValueError('此机器人当前无法安全到达该分区。') from error

    def active(self, robot):
        order = self.orders.get(robot)
        return order is not None and order['status'] != 'resumed'

    def override(self, robot, command, state, now):
        if not self.active(robot):
            return command
        order = self.orders[robot]
        if order['status'] in ('queued', 'moving', 'yielding'):
            if order['action'] == 'altitude':
                if abs(state['position'][2] - order['target'][2]) <= .08 and abs(state['velocity'][2]) <= .15:
                    self.motion_status(robot, 'arrived', now)
                    return {'skill': 'hold', 'reason': 'operator_hold'}
                return {'skill': 'move', 'target': order['target'], 'role': 'operator_altitude',
                        'origin': {'source': 'operator', 'command_id': order['id']}}
            search = self.actors[robot].search
            sector = order['sector']
            if search.goal == sector:
                return command
            arrived = math.dist(state['position'][:2], search.sectors[sector]['position'][:2])
            status = 'arrived' if arrived <= search.cfg.get('arrival_tolerance', .8) else 'blocked'
            self.motion_status(robot, status, now)
        return {'skill': 'hold', 'reason': 'operator_hold'}

    def motion_status(self, robot, status, now):
        order = self.orders.get(robot)
        if (order and order['status'] in ('queued', 'moving', 'yielding')
                and order['status'] != status):
            order['status'] = status
            self.log.write(event='operator_patrol_status', sim_time=now, **order)

    def annotate(self, robots):
        for robot, row in robots.items():
            reason = self.unavailable(robot)
            row['operator_available'] = not reason
            row['operator_unavailable_reason'] = reason
            if robot in self.orders:
                row['operator_command'] = dict(self.orders[robot])


def parse_instruction(request):
    if not isinstance(request, str) or len(request) > 96:
        raise ValueError('请输入一条不超过 96 字的指令。')
    value = unicodedata.normalize('NFKC', request).strip().rstrip('。.!！')
    value = re.sub(r'^(?:请|帮我)\s*', '', value)
    if re.fullmatch(r'(?:暂停(?:巡检|一下)?|原地(?:等待|待命)|停一下)', value):
        return 'pause', None
    if re.fullmatch(r'(?:恢复(?:自主)?巡检|继续(?:自主)?巡检|继续任务)', value):
        return 'resume', None
    visit = re.fullmatch(r'(?:去往?|前往|巡检|飞到)\s*(?:分区\s*)?([GU]-[A-Za-z0-9-]+)(?:\s*分区)?', value, re.I)
    if visit:
        return 'visit', visit[1].upper()
    height = re.fullmatch(r'(飞低|飞高|降高|下降|降低|上升|升高)\s*'
                          r'(?:(一点|一些|点|一会儿)|(\d+(?:\.\d+)?)\s*(?:米|[mM]))?'
                          r'(?:飞行)?(?:高度)?', value)
    if height:
        amount = float(height[3]) if height[3] else 1.
        if not .1 <= amount <= 5.:
            raise ValueError('每次高度调整需在 0.1 到 5 米之间。')
        return 'altitude', amount * (-1 if height[1] in ('飞低', '降高', '下降', '降低') else 1)
    raise ValueError('未识别指令。可输入“飞低一些”“下降 2 米”“暂停巡检”或“前往 G-1-001”。')
