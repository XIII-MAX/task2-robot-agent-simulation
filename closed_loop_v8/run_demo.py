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
from .agent import RobotAgent,validate_tool_call
from .models import AgentModel,ModelProfile
from .model_config import load_settings
from .recording import Recorder
from .skills import SkillGateway
from .isaac_environment import IsaacEnvironment
from .acceptance import validate_mission_assets,live_evidence
from .presentation import activity_camera,build_tasks,DEFAULT_MISSION
from .patrol import PatrolProgress
from .incident import IncidentMission


class EventLog:
    def __init__(self,path):
        import threading
        self.handle=Path(path).open('w',encoding='utf-8');self.lock=threading.Lock()
    def write(self,**event):
        with self.lock:
            if self.handle.closed:return
            self.handle.write(json.dumps(event,ensure_ascii=False)+'\n');self.handle.flush()
    def close(self):
        with self.lock:self.handle.close()


def prepare_session(config,output,port,session):
    """Warm the actual scene without instantiating an Agent or model client."""
    cfg=json.loads(Path(config).read_text());validate_mission_assets(cfg)
    cfg.update(interactive_view=True,follow_camera_agents=[])
    if not cfg.get('preserve_configured_camera'):cfg['camera_eye'],cfg['camera_target']=activity_camera(cfg)
    out=Path(output);out.mkdir(parents=True,exist_ok=False)
    (out/'manifest.json').write_text(json.dumps({'mode':'prepared','scene':cfg,'robots':list(cfg['starts']),'tasks':{},'model_profiles':{},'mission':cfg.get('mission','')}))
    (out/'events.jsonl').write_text('')
    from .isaac_adapter import IsaacAdapter
    if cfg.get('cooperation'):
        from .cooperation_adapter import CooperationAdapter
        adapter=CooperationAdapter(cfg,out)
    else:adapter=IsaacAdapter(cfg,out)
    session['adapter']=adapter
    startup=json.loads((out/'startup.json').read_text());startup['ready_seconds']=startup['phases'][-1]['seconds']
    (out/'startup.json').write_text(json.dumps(startup))
    gateway=SkillGateway(adapter,{},cfg['bounds']);environment=IsaacEnvironment(gateway,cfg['sensor_radius'],mission_policy=cfg)
    environment.restart_root=Path(__file__).resolve().parents[1]/'runs';environment.ready_to_restart=True
    environment.serve(port);recorder=Recorder(out,'prepared');adapter.sensor_time=0.
    metadata={'frame':0,'sim_time':0.,'agents':{a:adapter.state(a) for a in adapter.robots},'objects':{},'actions':{},'patrol':PatrolProgress(cfg).snapshot(),'camera':adapter.camera_metadata()}
    if cfg.get('cooperation'):
        from .cooperation_run import atomic_json,shared_task
        patrol_only=bool(cfg['cooperation'].get('patrol_only'))
        actors={a:{'task':shared_task(a,patrol_only),'received':False,'received_at':0.,'pending':False,'decision':None,'action':None,
                   'cooperation':{'phase':'awaiting_model','role':None,'ready':False,'tracker_age':None}} for a in adapter.robots}
        metadata['cooperation_mission']={'phase':'waiting','roles':{},'proposal':None,'metrics':{},'target':None}
        public={'actors':actors,'frame':metadata.copy(),'communications':[],'decision_count':0,'tasks':{a:r['task'] for a,r in actors.items()},'recorded_image':'frames/000000.jpg','recorded_cameras':{adapter.observer_actor:'frames/'+adapter.observer_actor+'_000000.jpg'}}
        metadata['public_state']=public.copy();recorder.write(adapter.rgb(),metadata,{adapter.observer_actor:adapter.observer_rgb()});atomic_json(out/'public_snapshot.json',public)
    else:recorder.write(adapter.rgb(),metadata)
    recorder.close();(out/'summary.json').write_text(json.dumps({'prepared':True,'completed':False,'model_calls':0}))
    print('SCENE_PREPARED_NO_MODEL_CALLS',flush=True)
    try:
        while not environment.stop_requested and environment.restart_requested is None:
            environment.process_requests();time.sleep(.015)
        return environment.restart_requested
    finally:environment.close()


def run(config,output,mode='live',seconds=60.,profiles=None,port=31850,mission=None,focus_activity=False,keep_viewer=False,session=None,*,continuous_patrol=False):
    startup_started=time.perf_counter()
    cfg=json.loads(Path(config).read_text());out=Path(output)
    if cfg.get('cooperation'):
        from .cooperation_run import run_cooperation
        return run_cooperation(config,output,mode,seconds,profiles,port,mission,keep_viewer,session,continuous_patrol=continuous_patrol)
    record_stride=cfg.get('record_stride',2)
    if type(record_stride) is not int or not 1<=record_stride<=30:raise ValueError('record_stride must be an integer from 1 to 30')
    validate_mission_assets(cfg);cfg['require_nurec']=True
    mission=mission or cfg.get('mission',DEFAULT_MISSION);tasks=build_tasks(cfg,mission)
    if focus_activity and not cfg.get('preserve_configured_camera'):
        cfg['camera_eye'],cfg['camera_target']=activity_camera(cfg);cfg['overview_mode']='robot_activity'
    if keep_viewer:cfg.update(interactive_view=True,resolution=[1920,1080],follow_camera_agents=[])
    profile_config=load_settings(profiles) if mode!='rule_fallback' else None
    out.mkdir(parents=True,exist_ok=False)
    log=EventLog(out/'events.jsonl')
    agents={}
    # This entire preflight happens before importing/launching Isaac.
    try:
        for a in cfg['starts']:
            profile=None;model=None
            if mode!='rule_fallback':
                if profile_config:
                    profile=profile_config.for_agent(a,mode)
                else:profile=ModelProfile.from_env(mode=mode)
                model=AgentModel(a,log,profile)
            agents[a]=RobotAgent(a,model,mode,incident_mode=bool(cfg.get('incident')))
    except Exception:
        log.close();raise
    manifest={'mode':mode,'model_live_verified':False,'scene':cfg,'robots':list(agents),'mission':mission,'tasks':tasks,
              'control':{'ground':'articulation_wheel_velocity','aerial':'body_force_torque_feedback'},
              'perception':'camera frustum + PhysX visibility + simulator semantic labels and A2A reports; not VLM recognition' if cfg.get('incident') else 'local structured range observations; RGB recorded separately',
              'mission_semantics':'survey, report, model dispatch, evidence verification, virtual isolation, resume survey; no repair/removal' if cfg.get('incident') else 'search, approach, verify and mark safe; no physical carrying',
              'simulation_dt':1/120,'video_sample_fps':30/record_stride,'source_frames':'Isaac rendered RGB',
              'model_profiles':{a:(dict(provider=x.model.profile.provider,model=x.model.model) if x.model else None) for a,x in agents.items()}}
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    from .isaac_adapter import IsaacAdapter
    warm=bool(session is not None and session.get('adapter'))
    if warm:
        adapter=session['adapter'];adapter.output_dir=out;adapter.reset_episode()
        (out/'import_audit.json').write_text(json.dumps(adapter.import_audit,indent=2))
    else:
        adapter=IsaacAdapter(cfg,out)
        if session is not None:session['adapter']=adapter
    (out/'startup.json').write_text(json.dumps({'ready':True,'warm':warm,'ready_seconds':time.perf_counter()-startup_started,'phase':'场景已就绪'}))
    gateway=SkillGateway(adapter,{} if cfg.get('incident') else {'P1':cfg['object_position']},cfg['bounds'],
        ground_reference_z=cfg.get('ground_reference_z',0.),altitude_range=cfg.get('altitude_range',(.4,10.)),
        arrival=.12 if cfg.get('navigation_map') else .35,operation_range=float(cfg.get('inspection_range',1.)))
    if cfg.get('verification_owner'):
        for obj in gateway.objects.values():obj['assigned_actor']=cfg['verification_owner']
    patrol=PatrolProgress(cfg)
    incident=IncidentMission(cfg,adapter,gateway,tasks,log) if cfg.get('incident') else None
    environment=IsaacEnvironment(gateway,cfg['sensor_radius'],mission_policy=cfg);environment.serve(port)
    if session is not None:environment.restart_root=Path(__file__).resolve().parents[1]/'runs'
    for actor,task in tasks.items():log.write(event='task_received',agent_id=actor,sim_time=0.,task=task)
    recorder=Recorder(out,mode);pool=ThreadPoolExecutor(max_workers=len(agents))
    pending={};pending_epochs={};active={};last_result={};next_decision={a:0 for a in agents};action_origins={}
    known={a:{} for a in agents};traveled={a:0. for a in agents};last_positions={a:adapter.state(a)['position'] for a in agents}
    complete_at=None;started=time.perf_counter();decision_failures=0
    def publish(sender,payload,states,sim_time):
        result=environment.broadcast(sender,payload,'observation-'+uuid.uuid4().hex,gateway.epochs[sender])
        for envelope in result.get('delivered',[]):log.write(event='a2a_neighbor_message',**envelope)
    try:
        for frame in range(int(seconds*30)):
            environment.process_requests()
            if environment.stop_requested:break
            sim_time=frame/30
            states={a:adapter.state(a) for a in agents}
            gateway.update(sim_time)
            if incident:incident.tick(sim_time)
            for actor in patrol.update(states):
                log.write(event='patrol_waypoint_reached',agent_id=actor,sim_time=sim_time,patrol=patrol.snapshot()['actors'][actor])
            for a,state in states.items():
                traveled[a]+=math.dist(state['position'],last_positions[a]);last_positions[a]=state['position']
                perception=environment.sense(a);local=perception['objects']
                for obj in local:
                    oid=obj['id']
                    if known[a].get(oid,{}).get('status')!=obj['status']:
                        known[a][oid]=copy.deepcopy(obj)
                        if obj.get('observation_source')!='a2a_report':
                            publish(a,{'objects':[obj]},states,sim_time)
                            log.write(event='target_observed',agent_id=a,sim_time=sim_time,object=copy.deepcopy(obj))
                if a in active:
                    result=gateway.get(a,active[a])
                    if result['status']!='running':
                        last_result[a]=result;log.write(event='action_result',sim_time=sim_time,**result)
                        del active[a];next_decision[a]=sim_time
                if a in pending and pending[a].done():
                    future=pending.pop(a)
                    decision_epoch=pending_epochs.pop(a)
                    try:
                        calls=future.result()
                        log.write(event='agent_decision_received',agent_id=a,sim_time=sim_time,mode=mode,
                                  explanation=agents[a].last_explanation,model_receipt=agents[a].last_receipt,
                                  requested_tools=[c.get('function',{}).get('name') for c in calls])
                    except Exception as exc:
                        decision_failures+=1;adapter.stop(a);calls=[]
                        log.write(event='agent_decision_error',agent_id=a,mode=mode,error_type=type(exc).__name__,sim_time=sim_time)
                    for call in calls:
                        try:
                            skill,args=validate_tool_call(call)
                            if skill=='communicate':
                                result=environment.broadcast(a,{'message':args['message']},call['id'],decision_epoch)
                                for envelope in result.get('delivered',[]):log.write(event='a2a_neighbor_message',**envelope)
                            else:
                                wire_args=dict(args,action_id=a+'-'+call['id'],epoch=decision_epoch)
                                result=environment.rpc(a,'tools/call',{'name':skill,'arguments':wire_args})['structuredContent']
                                for envelope in result.get('delivered',[]):log.write(event='a2a_neighbor_message',**envelope)
                                if result['status']=='running':active[a]=result['action_id']
                                if result.get('action_id') in gateway.actions and agents[a].last_receipt:
                                    action_origins[result['action_id']]=copy.deepcopy(agents[a].last_receipt)
                                if incident and skill=='navigate' and result.get('status')=='running':incident.on_navigation(a,agents[a].last_receipt)
                            if mode!='rule_fallback':agents[a].feedback(call['id'],result)
                            log.write(event='skill_requested',mode=mode,sim_time=sim_time,agent_id=a,skill=skill,args=args,result=result,
                                      explanation=agents[a].last_explanation,model_receipt=agents[a].last_receipt)
                        except (ValueError,KeyError,TypeError):
                            if mode!='rule_fallback':agents[a].feedback(call.get('id','invalid'),{'status':'rejected','reason':'invalid_tool_call'})
                    next_decision[a]=sim_time+.7
                if complete_at is None and a not in active and a not in pending and sim_time>=next_decision[a] and agents[a].rounds<cfg.get('max_agent_rounds',64):
                    neighbors=[dict(id=b,kind=s['kind'],position=s['position']) for b,s in states.items() if b!=a and math.dist(s['position'][:2],state['position'][:2])<=environment.communication_range]
                    messages=perception['messages']
                    goal=patrol.goal(a)
                    observation={'self':copy.deepcopy(state),'objects':local,'messages':messages,
                                 'neighbors':neighbors,'sector':goal,'frame':frame,'sim_time':sim_time,
                                 'last_result':last_result.get(a),'bounds':cfg['bounds'],'active_action':None,
                                 'mode':mode,'epoch':gateway.epochs[a],'task':copy.deepcopy(tasks[a])}
                    observation['patrol']=dict(patrol.snapshot()['actors'][a],complete=patrol.done(a))
                    observation['perception_source']=perception['sensor_mode']
                    observation['flight_envelope']={'ground_reference_z':gateway.ground_reference_z,
                        'height_above_reference_range':list(gateway.altitude_range),'frame_id':'world_meters'}
                    observation['reachable_waypoints']=[] if patrol.done(a) else [goal]
                    if state['kind']=='ground':
                        observation['reachable_waypoints'] += [obj.get('approach_position',obj['position'][:2]) for obj in local if obj.get('assigned_actor',a)==a and obj['status'] not in ('contained','safe')]
                    if agents[a].needs_decision(observation):
                        environment.acknowledge(a,[m['messageId'] for m in messages])
                        pending_epochs[a]=gateway.epochs[a]
                        pending[a]=pool.submit(agents[a].decide,observation)
                        log.write(event='agent_observation',agent_id=a,sim_time=sim_time,observation=observation)
            will_record=frame%record_stride==0
            if incident:adapter.direct_incident_view(incident.snapshot())
            adapter.tick(render=will_record) if record_stride!=2 else adapter.tick()
            adapter.sensor_time=sim_time+1/30
            if will_record:
                metadata={'frame':frame,'sim_time':sim_time+1/30,'agents':{a:adapter.state(a) for a in agents},
                          'actions':{a:gateway.get(a,x) for a,x in active.items()},
                          'objects':copy.deepcopy(gateway.objects),'explanations':{a:x.last_explanation for a,x in agents.items()},'patrol':patrol.snapshot(),
                          'incident_mission':incident.snapshot() if incident else None,'camera':adapter.camera_metadata()}
                recorder.write(adapter.rgb(),metadata,{a:adapter.rgb(a) for a in adapter.follow_cameras})
            if frame%90==0:print('FRAME',frame,'TIME',round(sim_time,1),'OBJECTS',gateway.objects,'ACTIVE',active,flush=True)
            done=incident.ready_to_complete(patrol.snapshot()) if incident else all(o['status']=='safe' for o in gateway.objects.values()) and (patrol.snapshot()['complete'] or not cfg.get('patrol_routes'))
            if done:
                if incident:incident.mark_complete()
                if complete_at is None:complete_at=sim_time;log.write(event='mission_completed',sim_time=sim_time)
                if sim_time-complete_at>=6 and not active and not pending:break
            if time.perf_counter()-started>cfg.get('wall_time_budget_seconds',600):raise TimeoutError('wall-time budget exhausted')
        all_actions=[gateway.get(x['agent_id'],x['action_id']) for x in gateway.actions.values()]
        proof=live_evidence(all_actions,action_origins,agents)
        summary={'completed':complete_at is not None and not active and not pending,'stopped_by_user':environment.stop_requested,'mode':mode,'model_live_verified':mode=='live' and proof['verified'],
                 'sim_time':round((frame+1)/30,3),'wall_time':round(time.perf_counter()-started,3),
                 'distance_traveled':traveled,'final_states':{a:adapter.state(a) for a in agents},
                 'objects':gateway.objects,'actions':all_actions,'live_evidence':proof,
                 'inference_drained':not pending,
                 'agent_decision_failures':decision_failures,'decision_rounds':{a:x.rounds for a,x in agents.items()},
                 'model_calls':{a:(x.model.calls if x.model else 0) for a,x in agents.items()},
                 'surface_guard':copy.deepcopy(adapter.surface_audit),
                 'patrol':patrol.snapshot(),
                 'incident_mission':incident.snapshot() if incident else None,
                 'peer_guard':copy.deepcopy(adapter.peer_audit),
                 'limitations':[cfg.get('scale_note'),cfg.get('collision_note'),'Structured range sensing, not VLM recognition','No physical carrying']}
        adapter.capture(out/'final_overview.png')
        for actor in adapter.follow_cameras:adapter.capture(out/('final_'+actor+'.png'),actor)
        manifest.update(model_live_verified=summary['model_live_verified'],live_evidence=proof,nurec_volumes=adapter.nurec_volumes)
        (out/'manifest.json').write_text(json.dumps(manifest,indent=2,allow_nan=False))
        temporary=out/'summary.tmp.json';temporary.write_text(json.dumps(summary,indent=2,allow_nan=False));temporary.replace(out/'summary.json')
        print('DEMO_SUMMARY',json.dumps({k:v for k,v in summary.items() if k in ('completed','mode','sim_time','wall_time','distance_traveled','agent_decision_failures')}),flush=True)
        if keep_viewer and not environment.stop_requested:
            environment.ready_to_restart=True
            print('INSPECTION_READY physics frozen at final recorded state',flush=True)
            while not environment.stop_requested and environment.restart_requested is None:
                environment.process_requests();time.sleep(.015)
            if session is not None:session['next_job']=environment.restart_requested
        return summary
    except BaseException as exc:
        import traceback
        traceback.print_exc()
        (out/'failure.json').write_text(json.dumps({'type':type(exc).__name__,'error':str(exc)}))
        raise
    finally:
        for future in pending.values():future.cancel()
        pool.shutdown(wait=True,cancel_futures=True);environment.close();recorder.close();log.close()
        if session is None:adapter.close()


def main():
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    p.add_argument('--mode',choices=['live','mock','rule_fallback'],default='live');p.add_argument('--seconds',type=float,default=60);p.add_argument('--profiles','--llm-config',dest='profiles');p.add_argument('--port',type=int,default=31850)
    p.add_argument('--mission-file');p.add_argument('--focus-activity',action='store_true')
    p.add_argument('--keep-viewer',action='store_true')
    p.add_argument('--persistent',action='store_true')
    p.add_argument('--continuous-patrol',action='store_true')
    p.add_argument('--prepare-only',action='store_true')
    a=p.parse_args();mission=json.loads(Path(a.mission_file).read_text()).get('mission') if a.mission_file else None
    session={} if a.persistent else None
    try:
        if a.prepare_only:
            if session is None:raise ValueError('prepare-only requires persistent session')
            job=prepare_session(a.config,a.output,a.port,session)
            if job is None:return
            a.output=job['output'];mission=job['mission'];a.seconds=job['seconds'];a.mode='live'
            a.continuous_patrol=job.get('continuous_patrol',False)
        while True:
            summary=run(a.config,a.output,a.mode,a.seconds,a.profiles,a.port,mission,a.focus_activity,a.keep_viewer,session,continuous_patrol=a.continuous_patrol)
            job=session.pop('next_job',None) if session is not None else None
            if not job:break
            a.output=job['output'];mission=job['mission'];a.seconds=job['seconds']
            a.continuous_patrol=job.get('continuous_patrol',False)
    finally:
        if session and session.get('adapter'):session['adapter'].close()
    if not summary['completed'] and not summary['stopped_by_user']:raise SystemExit('mission incomplete; inspect summary.json and events.jsonl')


if __name__=='__main__':main()
