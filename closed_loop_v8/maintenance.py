"""Physical evidence gates and private Agent turns for the maintenance cell."""

import math

from .model_config import load_settings
from .models import AgentModel, ModelProfile


DEBRIS = '/World/Obstruction'
LANE_Y = -0.34
CHECKPOINT_X = -0.58
EXIT_X = 1.38
PICKUP = (0.52, LANE_Y, 0.02575)
DROP = (0.50, 0.33, 0.02575)

ACTIONS = {
    'begin_patrol': ('H1', '从起点步行到通道等待线，准备测距。'),
    'report_obstruction': ('H1', '报告堵塞并在安全线前等待。'),
    'remove_obstruction': ('M1', '确认进入维护区的许可后，夹取障碍并移到回收位。'),
    'report_release': ('M1', '报告机械臂已释放障碍并退出通行带。'),
    'verify_lane': ('H1', '用本机测距复查并步行通过原阻塞位置。'),
    'report_passage': ('H1', '报告已通过原阻塞点的测量结果。'),
}

POLICY = {
    'begin_patrol': '本机直立、等待线已加载且处于安全起点时即可开始巡检。当前任务仅到等待线，不进入待清障通行区。无需同伴消息。',
    'report_obstruction': '这是由你发起的首次报告，无需同伴消息。自己的通行带有效命中且已到等待线即满足报告条件。报告是通信动作，报告后保持等待。',
    'remove_obstruction': '收到 H1 的 report_obstruction，且本机在回收位可用、夹爪张开时，即可调用抓移技能。',
    'report_release': '物体被抬起后落在回收区、连续稳定至少 0.5 秒，且夹爪已退出通行带，即可报告释放。',
    'verify_lane': '收到 M1 的 report_release，且自己的五条测距射线没有命中通行带障碍，即可开始步行复核。',
    'report_passage': '自身前向坐标达到或超过出口线、保持直立时，可以回报通行。无需等待其他机器人确认本机位置。',
}


def placement_verified(position, speed, highest_z, initial_z=PICKUP[2], drop=DROP):
    return (math.dist(position, drop) <= 0.085 and abs(position[2] - drop[2]) <= 0.025
            and speed < 0.04 and highest_z - initial_z >= 0.12)


class MaintenanceAgents:
    """Each robot owns its model session and receives snapshots of its own inbox."""

    def __init__(self, mode, settings, log, *, actions=None, policies=None, destinations=None):
        self.mode = mode
        self.log = log
        self.actions = actions or ACTIONS
        self.policies = policies or POLICY
        self.destinations = destinations or {}
        self.outbox = {actor: [] for actor, _ in self.actions.values()}
        self.clients = {}
        if mode == 'live':
            config = load_settings(settings)
            for actor in self.outbox:
                profile = config.for_agent(actor, 'live') if config else ModelProfile.from_env(mode='live')
                self.clients[actor] = AgentModel(actor, log, profile)

    def decide(self, action, observation, tick):
        actor, duty = self.actions[action]
        destinations = self.destinations.get(action, ('M1' if actor == 'H1' else 'H1',))
        inbox = [event for sender, sent in self.outbox.items() if sender != actor
                 for event in sent if actor in event['recipients']]
        inbox.sort(key=lambda event: event['tick'])
        if self.mode == 'live':
            instruction = (
                f'你是机器人 {actor}。当前职责：{duty} {self.policies[action]} 只使用传入观测和收到的消息。'
                f'如果可以执行，返回 {{"action":"{action}","message":"简短中文说明"}}。'
                '如果收到的证据不足，返回 {"action":"wait","message":"原因"}。'
                '不要编造数值，也不要调用其他机器人的控制器。'
            )
            for attempt in range(3):
                try:
                    decision = self.clients[actor].decide('maintenance',instruction,
                        {'observation':observation,'received':inbox},tick=tick)
                    break
                except ValueError as error:
                    if str(error) not in ('invalid model JSON','model decision must be an object') or attempt==2:
                        raise
                    self.log.write(event='maintenance_model_format_retry',agent_id=actor,action=action,
                                   tick=tick,attempt=attempt+1)
            receipt = self.clients[actor].last_receipt
            if not receipt or not receipt['response_id']:
                raise ValueError(f'{actor} model receipt missing')
        else:
            decision = {'action': action, 'message': duty}
            receipt = {'owner': actor, 'mode': 'preflight', 'response_id': None}
        message = decision.get('message')
        if decision.get('action') != action or not isinstance(message, str) or not message.strip():
            raise ValueError(f'{actor} did not authorize {action}')
        event = dict(event='maintenance_message', sender=actor, recipient='、'.join(destinations),
                     recipients=list(destinations), action=action,
                     message=message.strip()[:180], evidence=observation, tick=tick, receipt=receipt)
        self.outbox[actor].append(event)
        self.log.write(**event)
        return event
