"""Read the accepted showcase and derive bounded, evidence-backed timeline markers."""

from functools import lru_cache
import json
from pathlib import Path
import re


def accepted_recording(project):
    project = Path(project)
    try:
        settings = json.loads((project / 'config' / 'platform.json').read_text(encoding='utf-8'))
        run = settings.get('showcase_recording', '')
        if not re.fullmatch(r'platform_[A-Za-z0-9_-]+', run):
            return None
        parent = project / 'runs' / run
        summary = json.loads((parent / 'recording' / 'summary.json').read_text(encoding='utf-8'))
        if summary.get('completed') and summary.get('model_live_verified'):
            return parent
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return None


MILESTONES = {
    'wide_search_target_discovered': ('task', '首次发现目标'),
    'wide_search_air_lock': ('task', '空中连续锁定'),
    'cooperation_first_joint_hold': ('task', '首次联合围控'),
    'cooperation_observation_fault_injected': ('alert', '观测断链注入'),
    'cooperation_paused': ('alert', '成员暂停协作'),
    'cooperation_mission_completed': ('task', '联合任务完成'),
    'lane_incident_verified_clear': ('task', '异常复验放行'),
    'fleet_patrol_resumed': ('task', '机队继续巡检'),
    'h1_patrol_resumed': ('task', 'H1 加入巡检'),
    'h1_patrol_checkpoint': ('action', 'H1 到达通道巡检点'),
    'h1_patrol_stopped': ('alert', 'H1 巡检保护停步'),
    'incident_detected': ('alert', '发现异常'),
    'incident_verified': ('task', '完成现场复核'),
    'incident_mission_completed': ('task', '任务完成'),
}


@lru_cache(maxsize=4)
def timeline(path, modified_ns, file_size):
    markers = {}
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            try:
                row = json.loads(line)
                event, time = row.get('event'), float(row['sim_time'])
                if not 0 <= time < 1e7:
                    continue
            except (ValueError, KeyError, TypeError):
                continue
            actor = row.get('agent_id') or row.get('observer') or row.get('source') or row.get('actor') or row.get('scout') or ''
            if event in MILESTONES:
                lane, label = MILESTONES[event]
                key = event
            elif event == 'cooperation_go':
                lane, label = 'task', '合同执行 ' + str(row.get('proposal', {}).get('id', ''))
                key = (event, label)
            elif event == 'a2a_neighbor_message':
                lane, label = 'message', f"{actor} → {row.get('destination', '')} · {row.get('kind', '消息')}"
                key = (event, int(time // 30))
            elif event in ('agent_decision_received', 'action_result'):
                lane, label = 'action', '模型动作' if event == 'agent_decision_received' else '动作回执'
                key = (lane, int(time // 30))
            else:
                continue
            markers.setdefault(key, {'lane': lane, 'time': time, 'label': label, 'actor': actor})
    return sorted(markers.values(), key=lambda item: item['time'])
