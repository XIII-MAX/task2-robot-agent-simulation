"""Operator handoff for one robot in a running cooperative patrol."""

import math
from uuid import uuid4


class PatrolCommands:
    def __init__(self, run_id, actors, adapter, vision, pending, log):
        self.run_id = run_id
        self.actors = actors
        self.adapter = adapter
        self.vision = vision
        self.pending = pending
        self.log = log
        self.orders = {}
        self.invalidated = set()

    def unavailable(self, robot):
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
        if not isinstance(robot, str) or robot not in self.actors:
            raise ValueError('该机器人不支持单机巡检指令。')
        if action not in ('pause', 'resume', 'visit'):
            raise ValueError('无效的单机指令。')
        reason = self.unavailable(robot)
        if reason:
            raise ValueError(reason)
        if action == 'resume' and not self.active(robot):
            raise ValueError('该机器人已处于自主巡检模式。')
        search = self.actors[robot].search
        sector = body.get('sector')
        if action == 'visit':
            if not isinstance(sector, str):
                raise ValueError('请选择巡检分区。')
            self._check_sector(robot, search, sector, now)
        elif sector is not None:
            raise ValueError('暂停和恢复无需指定分区。')

        status = {'pause': 'paused', 'resume': 'resumed', 'visit': 'queued'}[action]
        order = dict(id=uuid4().hex, actor=robot, action=action, status=status,
                     sector=sector, issued_at=now, source='operator')
        self.orders[robot] = order
        if robot in self.pending:
            self.invalidated.add(self.pending[robot])
        search.goal = None
        self.adapter.stop(robot)
        if action == 'visit':
            search.claim_sector(sector, {'owner': robot, 'source': 'operator',
                                         'command_id': order['id']}, now)
        self.log.write(event='operator_patrol_command', sim_time=now, **order)
        return dict(order)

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
