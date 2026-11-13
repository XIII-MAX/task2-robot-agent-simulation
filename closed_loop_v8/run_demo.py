"""Independent robot actors; inference workers never touch Isaac APIs."""
from __future__ import annotations
import argparse
from concurrent.futures import ThreadPoolExecutor
import copy
import json
import math
from pathlib import Path
import time
import uuid
from .agent import RobotAgent
from .models import AgentModel,ModelProfile
from .recording import Recorder
from .skills import SkillGateway
from .isaac_environment import IsaacEnvironment


class EventLog:
    def __init__(self,path):
        import threading
        self.handle=Path(path).open('w',encoding='utf-8');self.lock=threading.Lock()
    def write(self,**event):
        with self.lock:self.handle.write(json.dumps(event,ensure_ascii=False)+'\n');self.handle.flush()
    def close(self):self.handle.close()


def run(config,output,mode='live',seconds=60.,profiles=None,port=31850):
    cfg=json.loads(Path(config).read_text());out=Path(output)
    out.mkdir(parents=True,exist_ok=False)
    log=EventLog(out/'events.jsonl')
    profile_config=json.loads(Path(profiles).read_text()) if profiles else None
    agents={}
    # This entire preflight happens before importing/launching Isaac.
    try:
        for a in cfg['starts']:
            profile=None;model=None
            if mode!='rule_fallback':
                if profile_config:
                    profile=ModelProfile(**profile_config[profile_config['agents'][a]])
                    if profile.mode!=mode:raise ValueError('profile and requested run modes differ')
                else:profile=ModelProfile.from_env(mode=mode)
                model=AgentModel(a,log,profile)
            agents[a]=RobotAgent(a,model,mode)
    except Exception:
        log.close();raise
    manifest={'mode':mode,'model_live_verified':False,'scene':cfg,'robots':list(agents),
              'control':{'ground':'articulation_wheel_velocity','aerial':'body_force_torque_feedback'},
              'perception':'local structured range observations; RGB recorded separately',
              'mission_semantics':'search, approach, verify and mark safe; no physical carrying',
              'simulation_dt':1/120,'video_sample_fps':15,'source_frames':'Isaac rendered RGB',
              'model_profiles':{a:(dict(provider=x.model.profile.provider,model=x.model.model) if x.model else None) for a,x in agents.items()}}
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    from .isaac_adapter import IsaacAdapter
    adapter=IsaacAdapter(cfg,out);gateway=SkillGateway(adapter,{'P1':cfg['object_position']},cfg['bounds'])
    environment=IsaacEnvironment(gateway,cfg['sensor_radius']);environment.serve(port)
    recorder=Recorder(out,mode);pool=ThreadPoolExecutor(max_workers=len(agents))
    pending={};pending_epochs={};active={};last_result={};next_decision={a:0 for a in agents};mailboxes={a:[] for a in agents}
    known={a:{} for a in agents};traveled={a:0. for a in agents};last_positions={a:adapter.state(a)['position'] for a in agents}
    complete_at=None;started=time.perf_counter();decision_failures=0
    def publish(sender,payload,states,sim_time):
        from closed_loop_v3.a2a import message as a2a_message
        message_id=uuid.uuid4().hex
        for receiver in agents:
            if receiver==sender or math.dist(states[sender]['position'][:2],states[receiver]['position'][:2])>12:continue
            envelope=a2a_message(data=copy.deepcopy(payload),role='ROLE_AGENT')
            envelope.update(messageId=message_id,source=sender,destination=receiver,sim_time=sim_time,**copy.deepcopy(payload))
            environment.send_message(sender,envelope)
            mailboxes[receiver].append(envelope)
            mailboxes[receiver]=mailboxes[receiver][-32:]
            log.write(event='a2a_neighbor_message',**envelope)
    try:
        for frame in range(int(seconds*30)):
            environment.process_requests()
            if environment.stop_requested:break
            sim_time=frame/30
            states={a:adapter.state(a) for a in agents}
            gateway.update(sim_time)
            for a,state in states.items():
                traveled[a]+=math.dist(state['position'],last_positions[a]);last_positions[a]=state['position']
                local=environment.sense(a)['objects']
                for obj in local:
                    oid=obj['id']
                    if known[a].get(oid,{}).get('status')!=obj['status']:
                        known[a][oid]=copy.deepcopy(obj);publish(a,{'objects':[obj]},states,sim_time)
                        log.write(event='target_observed',agent_id=a,sim_time=sim_time,object=copy.deepcopy(obj))
                if a in active:
                    result=gateway.get(a,active[a])
                    if result['status']!='running':
                        last_result[a]=result;log.write(event='action_result',sim_time=sim_time,**result)
                        del active[a];next_decision[a]=sim_time
                if a in pending and pending[a].done():
                    future=pending.pop(a)
                    decision_epoch=pending_epochs.pop(a)
                    try:calls=future.result()
                    except Exception as exc:
                        decision_failures+=1;adapter.stop(a);calls=[]
                        log.write(event='agent_decision_error',agent_id=a,mode=mode,error_type=type(exc).__name__,sim_time=sim_time)
                    for call in calls:
                        try:
                            skill=call['function']['name'];args=json.loads(call['function']['arguments'])
                            if skill=='communicate':
                                if set(args)!= {'message'} or not isinstance(args['message'],str) or len(args['message'])>1000:
                                    raise ValueError('invalid communication')
                                publish(a,{'message':args['message']},states,sim_time);result={'status':'succeeded','communication':True}
                            else:
                                wire_args=dict(args,action_id=a+'-'+call['id'],epoch=decision_epoch)
                                result=environment.rpc(a,'tools/call',{'name':skill,'arguments':wire_args})['structuredContent']
                                if result['status']=='running':active[a]=result['action_id']
                            if mode!='rule_fallback':agents[a].feedback(call['id'],result)
                            log.write(event='skill_requested',mode=mode,sim_time=sim_time,agent_id=a,skill=skill,args=args,result=result,
                                      explanation=agents[a].last_explanation)
                        except (ValueError,KeyError,TypeError):
                            if mode!='rule_fallback':agents[a].feedback(call.get('id','invalid'),{'status':'rejected','reason':'invalid_tool_call'})
                    next_decision[a]=sim_time+.7
                if a not in active and a not in pending and sim_time>=next_decision[a] and agents[a].rounds<64:
                    neighbors=[dict(id=b,kind=s['kind'],position=s['position']) for b,s in states.items() if b!=a and math.dist(s['position'][:2],state['position'][:2])<=12]
                    observation={'self':copy.deepcopy(state),'objects':local,'messages':copy.deepcopy(mailboxes[a]),
                                 'neighbors':neighbors,'sector':cfg['sectors'][a],'frame':frame,'sim_time':sim_time,
                                 'last_result':last_result.get(a),'bounds':cfg['bounds'],'active_action':None,
                                 'mode':mode,'epoch':gateway.epochs[a]}
                    if agents[a].needs_decision(observation):
                        mailboxes[a].clear()
                        pending_epochs[a]=gateway.epochs[a]
                        pending[a]=pool.submit(agents[a].decide,observation)
                        log.write(event='agent_observation',agent_id=a,sim_time=sim_time,observation=observation)
            adapter.tick()
            if frame%2==0:
                metadata={'frame':frame,'sim_time':sim_time+1/30,'agents':{a:adapter.state(a) for a in agents},
                          'actions':{a:gateway.get(a,x) for a,x in active.items()},
                          'objects':copy.deepcopy(gateway.objects),'explanations':{a:x.last_explanation for a,x in agents.items()}}
                recorder.write(adapter.rgb(),metadata,{'G1':adapter.rgb('G1'),'U1':adapter.rgb('U1')})
            if frame%90==0:print('FRAME',frame,'TIME',round(sim_time,1),'OBJECTS',gateway.objects,'ACTIVE',active,flush=True)
            if all(o['status']=='safe' for o in gateway.objects.values()):
                if complete_at is None:complete_at=sim_time;log.write(event='mission_completed',sim_time=sim_time)
                if sim_time-complete_at>=6:break
            if time.perf_counter()-started>600:raise TimeoutError('wall-time budget exhausted')
        summary={'completed':complete_at is not None,'mode':mode,'model_live_verified':mode=='live' and all(x.model.successes>0 for x in agents.values()),
                 'sim_time':round((frame+1)/30,3),'wall_time':round(time.perf_counter()-started,3),
                 'distance_traveled':traveled,'final_states':{a:adapter.state(a) for a in agents},
                 'objects':gateway.objects,'actions':[gateway.get(x['agent_id'],x['action_id']) for x in gateway.actions.values()],
                 'agent_decision_failures':decision_failures,'decision_rounds':{a:x.rounds for a,x in agents.items()},
                 'model_calls':{a:(x.model.calls if x.model else 0) for a,x in agents.items()},
                 'limitations':[cfg.get('scale_note'),cfg.get('collision_note'),'Structured range sensing, not VLM recognition','No physical carrying']}
        (out/'summary.json').write_text(json.dumps(summary,indent=2))
        adapter.capture(out/'final_overview.png');adapter.capture(out/'final_ground.png','G1');adapter.capture(out/'final_drone.png','U1')
        print('DEMO_SUMMARY',json.dumps({k:v for k,v in summary.items() if k in ('completed','mode','sim_time','wall_time','distance_traveled','agent_decision_failures')}),flush=True)
        return summary
    except BaseException as exc:
        import traceback
        traceback.print_exc()
        (out/'failure.json').write_text(json.dumps({'type':type(exc).__name__,'error':str(exc)}))
        raise
    finally:
        for future in pending.values():future.cancel()
        pool.shutdown(wait=True,cancel_futures=True);environment.close();recorder.close();log.close();adapter.close()


def main():
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    p.add_argument('--mode',choices=['live','mock','rule_fallback'],default='live');p.add_argument('--seconds',type=float,default=60);p.add_argument('--profiles');p.add_argument('--port',type=int,default=31850)
    a=p.parse_args();summary=run(a.config,a.output,a.mode,a.seconds,a.profiles,a.port)
    if not summary['completed']:raise SystemExit('mission incomplete; inspect summary.json and events.jsonl')


if __name__=='__main__':main()
