"""Physical camera framing and time-correct public Agent control telemetry."""
import copy
import numpy as np

DEFAULT_MISSION='请十台机器人分别巡检各自区域，发现待检查目标后共享信息，由合适的地面机器人接近、复核并标记安全。'


def activity_camera(cfg,padding=7.,aspect=16/9):
    positions=[np.asarray(p,float) for p in cfg['starts'].values()]
    base=float(np.median([p[2] for p in positions]))
    positions += [np.array(p if len(p)==3 else p+[base],float) for p in cfg['sectors'].values()]
    if cfg.get('object_position'):positions.append(np.array(cfg['object_position'],float))
    points=np.array(positions);lo=points.min(axis=0);hi=points.max(axis=0);center=(lo+hi)/2
    span=np.maximum(hi[:2]-lo[:2]+2*padding,12);tan_h=20.955/(2*18);tan_v=tan_h/aspect
    height=max(span[0]/(2*tan_h),span[1]/(2*tan_v))
    eye=np.array([center[0],center[1]-height*.001,hi[2]+height]);target=np.array([center[0],center[1],base])
    return eye.tolist(),target.tolist()


def build_tasks(cfg,mission=DEFAULT_MISSION):
    if not isinstance(mission,str) or not 1<=len(mission.strip())<=2000:raise ValueError('任务需为1～2000字的文字')
    tasks={}
    for actor in cfg['starts']:
        ground=actor.startswith('G');instruction='巡检所分配地面区域；共享发现，按距离和能力接近、复核并标记安全。' if ground else '飞往所分配空中巡查点；发现目标后向邻近地面Agent报告，保持安全飞行。'
        tasks[actor]={'task_id':actor+'-patrol','mission':mission.strip(),'instruction':instruction,
                      'waypoint':copy.deepcopy(cfg['sectors'][actor]),'capabilities':['navigate','communicate','stop']+(['verify','mark_safe'] if ground else [])}
    return tasks


class ControlTimeline:
    def __init__(self,actors,events,tasks=None):
        self.actors=list(actors);self.tasks=tasks or {}
        self.events=[e for _,e in sorted(enumerate(events),key=lambda pair:(pair[1].get('sim_time',float('inf')),pair[0])) if 'sim_time' in e]

    def at(self,sim_time):
        state={a:{'task':copy.deepcopy(self.tasks.get(a)), 'received':False,'pending':False,'decision':None,'action':None,'communication':None} for a in self.actors}
        for event in self.events:
            if event['sim_time']>sim_time:break
            actor=event.get('agent_id');kind=event['event']
            if actor not in state:continue
            s=state[actor]
            if kind=='task_received':s.update(task=copy.deepcopy(event['task']),received=True,received_at=event['sim_time'])
            elif kind=='agent_observation':s['pending']=True
            elif kind=='agent_decision_received':
                s.update(pending=False,decision=copy.deepcopy(event));s.pop('error',None)
            elif kind=='agent_decision_error':s.update(pending=False,error='模型响应失败，保持位置')
            elif kind=='skill_requested':
                action=dict(event.get('result',{}),skill=event['skill'],args=copy.deepcopy(event.get('args',{})),requested_at=event['sim_time'])
                if event['skill']=='communicate':s['communication']=action
                else:s['action']=action
            elif kind=='action_result' and s['action'] and event.get('action_id')==s['action'].get('action_id'):
                s['action'].update(copy.deepcopy(event))
        return state
