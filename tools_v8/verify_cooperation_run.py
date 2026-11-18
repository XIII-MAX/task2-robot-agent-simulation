"""Fail-closed native joint-task acceptance, separate from mock model preflight."""
import argparse,hashlib,json
from pathlib import Path

def require(condition,message):
    if not condition:raise ValueError(message)


def verify_ground_actuators(audit,manifest):
    import math
    cfg=manifest['scene']
    if not cfg.get('long_road_navigation'):return
    declared=float(cfg.get('ground_motor_torque_limit_nm',40.));limits=audit.get('ground_drive_limits',{})
    require(math.isfinite(declared) and declared>0,'finite ground motor limit required')
    for actor in cfg['starts']:
        if not actor.startswith('G'):continue
        actual=limits.get(actor,{}).get('runtime_maximum_efforts_nm',[])
        require(len(actual)==2 and all(math.isfinite(x) and math.isclose(x,declared,rel_tol=1e-6,abs_tol=1e-6) for x in actual),'native ground motor limit missing or not enforced: '+actor)

def check_summary(s,manifest,live=True):
    require(s.get('native_physics') is True,'native physics required; fixture is not evidence')
    require(s.get('completed') is True,'joint mission not complete')
    require(len(manifest.get('robots',[]))>=10,'ten physical robots required')
    metrics=s.get('cooperation',{}).get('metrics',{});cfg=manifest.get('scene',{}).get('cooperation',{})
    require(metrics.get('hold_seconds',0)>=cfg.get('hold_seconds',10) and metrics.get('hold_displacement',0)>=cfg.get('minimum_target_displacement',.25),'moving joint hold missing')
    c=s['cooperation'];require(c.get('fault') and c.get('pause_observed') and c.get('tracker_changed'),'fault, joint pause and different tracker takeover required')
    guard=s.get('surface_guard',{});require(guard.get('violations')==0 and guard.get('gaussian_body_violations')==0,'surface/body guard violation')
    target=s.get('target_audit',{});require(target.get('runtime_pose_writes')==0 and target.get('support_violations')==0 and target.get('distance_m',0)>.5,'target must move through native force control without pose writes')
    require(s.get('communication',{}).get('maximum_fanout',99)<=4,'neighbor bound exceeded')
    require(s.get('inference_drained') is True,'inference not drained')
    if live:require(s.get('mode')=='live' and s.get('model_live_verified') is True,'real model run required')

def verify_search(root,summary,manifest,events,actions):
    import math
    search=summary.get('search_mission',{});discovery=search.get('discovery') or {};lock=search.get('lock') or {}
    require(discovery.get('sim_time',0)>=5.,'meaningful unknown search phase missing')
    require(lock.get('sim_time',0)>discovery['sim_time'],'air lock must follow discovery')
    starts=manifest['scene']['starts'];xs=[p[0] for a,p in starts.items() if a.startswith('G')]
    require(max(xs)-min(xs)>=25.,'ground initial distribution still local')
    selected={e['agent_id'] for e in actions if e['name']=='select_search_sector'};require(set(manifest['robots'])<=selected,'each robot needs its own model-selected search sector')
    initial=[e for e in events if e.get('event')=='wide_search_model_observation' and e['sim_time']<discovery['sim_time']]
    require(initial and all(e['observation'].get('target') is None and 'arena' not in e['observation'] for e in initial),'target truth leaked before native discovery')
    before=discovery['search_before_detection'];moving=[a for a,x in before.items() if x['distance']>=2.]
    require(len(moving)>=5 and any(a.startswith('G') for a in moving) and any(a.startswith('U') for a in moving),'both ground and aerial physical search required')
    visits=[e for e in events if e.get('event')=='search_sector_visited' and e['sim_time']<=discovery['sim_time']]
    require(len({e['body']['sector_id'] for e in visits})>=8,'insufficient actual sector visits before discovery')
    sectors={s['id']:s for s in manifest['scene']['cooperation']['exploration']['sectors']}
    require(all(math.dist(e['body']['position'][:2],sectors[e['body']['sector_id']]['position'][:2])<=.81 for e in visits),'reported sector visit lacks physical arrival')
    locks=[e for e in events if e.get('event')=='cooperation_target_lock_acquired' and e.get('continuous_seconds',0)>=.999]
    require(locks,'continuous native aerial lock missing')
    proof=search.get('discovery_evidence') or {};path=Path(proof.get('path','')).resolve()
    require(proof.get('generated') is False and path.is_relative_to(root) and path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest()==proof.get('sha256'),'raw native discovery image missing')
    return {'discovered_by':discovery['observer'],'discovered_at':discovery['sim_time'],'locked_by':lock['observer'],'locked_at':lock['sim_time'],'searching_robots_before_discovery':moving,'visited_before_discovery':len({e['body']['sector_id'] for e in visits}),'visited_total':search['visited_count'],'sectors_total':search['total']}

def verify_report_approaches(approaches,frames,minimum=2):
    import math
    require(len({e['agent_id'] for e in approaches})>=minimum,'distinct model-authorized report responders required')
    approached=[]
    for event in approaches:
        a=event['agent_id'];p=event['target']['position'];initial=math.dist(event['own_position'][:2],p[:2])
        distances=[math.dist(r['agents'][a]['position'][:2],p[:2]) for r in frames if r['sim_time']>=event['sim_time']]
        if distances and min(distances)<90 and initial-min(distances)>=20:approached.append(a)
    require(len(set(approached))>=minimum,'responders need physical long-range approach evidence')
    return sorted(set(approached))


def verify_factory_trackers(summary,events,actions,frames):
    """Audit actual tracking roles, including a finder already at the target.

    A second unselected report responder may still be en route when the task
    finishes. It is not a required member. Both actual tracking epochs must
    instead prove model acceptance/GO, prior movement and fresh native sight.
    """
    import math
    cooperation=summary['cooperation'];actors={cooperation['fault']['source'],cooperation['metrics']['proposal']['members']['tracker']}
    require(len(actors)==2 and all(a.startswith('U') for a in actors),'two distinct aerial tracker epochs required')
    report={}
    for actor in sorted(actors):
        proof=next((e for e in cooperation['evidence'] if e['tracker']==actor),None)
        require(proof is not None,'tracker native image epoch missing: '+actor)
        when=proof['sim_time'];epoch=proof['epoch']
        goes=[e for e in events if e.get('event')=='cooperation_go' and e.get('agent_id')==actor and e['sim_time']<=when and e['proposal']['epoch']==epoch and e['proposal']['members']['tracker']==actor]
        require(goes,'tracker never independently confirmed this epoch: '+actor);go=goes[-1]
        require(any(e['name']=='accept_team' and e['agent_id']==actor and e['args'].get('proposal_id')==go['proposal']['id'] and e['sim_time']<=go['sim_time'] for e in actions),'tracker epoch lacks own model acceptance: '+actor)
        observations=[e for e in events if e.get('event')=='native_target_observation' and e.get('agent_id')==actor and 0<=when-e['sim_time']<=1. and e['observation'].get('ray_hit_path','').startswith('/World/Dynamic/T1')]
        require(observations,'tracker lacks fresh native sight at tracking evidence: '+actor)
        trace=[f for f in frames if f['sim_time']<=when+1e-6]
        require(trace and when-trace[-1]['sim_time']<=1.,'tracker physical evidence frame missing: '+actor)
        travel=sum(math.dist(a['agents'][actor]['position'][:2],b['agents'][actor]['position'][:2]) for a,b in zip(trace,trace[1:]))
        distance=math.dist(trace[-1]['agents'][actor]['position'][:2],observations[-1]['observation']['position'][:2])
        require(travel>=20 and distance<=2.5,'tracker must actually search and arrive on station: '+actor)
        report[actor]={'epoch':epoch,'proposal_id':go['proposal']['id'],'native_tracking_evidence_time':when,'physical_distance_before_tracking_evidence':travel,'xy_target_distance_at_evidence':distance}
    return report

def verify_factory_ground(summary,manifest,events,frames):
    import math
    import numpy as np
    cfg=manifest['scene'];starts={a:p for a,p in cfg['starts'].items() if a.startswith('G')};target=cfg['cooperation']['arena']['center']
    require(len(starts)>=5,'five dispersed ground robots required')
    span=np.ptp(np.array(list(starts.values()))[:,:2],axis=0);require(span[0]>=400 and span[1]>=180,'whole-factory ground starts missing')
    minimum=min(math.dist(p[:2],target) for p in starts.values());require(minimum>=80,'target still too near initial ground team')
    discovery=summary['search_mission']['discovery'];before=discovery['search_before_detection']
    require(all(before.get(a,{}).get('distance',0)>=8 for a in starts),'every ground robot must actually search before discovery')
    visited={e['agent_id'] for e in events if e.get('event')=='search_sector_visited' and e['agent_id'] in starts and e['sim_time']<=discovery['sim_time']}
    require(len(visited)>=3,'ground search lacks arrivals in multiple actual districts')
    members=summary['cooperation']['metrics']['proposal']['members'];responders=[a for r,a in members.items() if r!='tracker'];traces={}
    for actor in responders:
        trace=[f['agents'][actor]['position'] for f in frames if f['sim_time']>=discovery['sim_time']]
        require(len(trace)>=2,'ground response trace missing')
        initial=math.dist(trace[0][:2],target);travel=sum(math.dist(a[:2],b[:2]) for a,b in zip(trace,trace[1:]))
        require(initial>=80 and travel>=80,'three cars must physically approach from distant factory districts')
        traces[actor]={'distance_at_discovery':initial,'physical_distance_after_discovery':travel}
    require(len(traces)>=3,'three distinct long-range ground responders required')
    continued={}
    for actor in sorted(set(starts)-set(responders)):
        trace=[f['agents'][actor]['position'] for f in frames if f['sim_time']>=discovery['sim_time']]
        travel=sum(math.dist(a[:2],b[:2]) for a,b in zip(trace,trace[1:]))
        arrivals=[e for e in events if e.get('event')=='search_sector_visited' and e.get('agent_id')==actor and e['sim_time']>discovery['sim_time']]
        require(travel>=20 and arrivals,'unselected ground robots must continue physical search and arrive after discovery')
        continued[actor]={'physical_distance_after_discovery':travel,'arrivals_after_discovery':len(arrivals)}
    return {'ground_initial_span':span.tolist(),'minimum_initial_target_distance':minimum,'ground_search_arrival_actors':sorted(visited),'long_range_ground_responders':traces,'continued_ground_search':continued,'ground_scope':'modeled visual road corridors with native source texture; not measured geometry'}

def verify_clear_core(summary,manifest,events,actions,frames):
    import math
    import numpy as np
    from closed_loop_v8.clear_core import quality_tiles,inside_core
    cfg=manifest['scene'];explore=cfg['cooperation']['exploration'];core=explore['clear_core'];air={a:p for a,p in cfg['starts'].items() if a.startswith('U')}
    span=np.ptp(np.array(list(air.values()))[:,:2],axis=0)
    require(span[0]>=400 and span[1]>=200,'distributed clear-core aerial starts missing')
    source=Path(core['source_index']);require(source.is_file() and hashlib.sha256(source.read_bytes()).hexdigest()==core['source_index_sha256'],'clear-core source provenance differs')
    tiles,threshold=quality_tiles(json.loads(source.read_text()),cfg['scene_scale'])
    require(tiles==core['tiles'] and threshold==core['quality_minimum_sample_count'],'clear-core mask does not match qualified source density')
    require(all(inside_core(s['position'],tiles) for s in explore['sectors'] if s['kind']=='aerial'),'search sector lies outside the quality core')
    target=cfg['cooperation']['arena']['center'];visits=[e for e in events if e.get('event')=='search_sector_visited' and e['agent_id'].startswith('U') and math.dist(e['body']['position'][:2],target)>100]
    districts={e['agent_id'] for e in visits};require(len(districts)>=3,'actual distant core exploration missing')
    discovery=summary['search_mission']['discovery']['sim_time']
    continued={e['agent_id'] for e in actions if e['name']=='select_search_sector' and e['agent_id'].startswith('U') and e['sim_time']>discovery}
    require(len(continued)>=2,'unselected scouts did not continue exploration after the report')
    approaches=[e for e in events if e.get('event')=='cooperation_report_response_started']
    factory=bool(explore.get('factory_ground'));approached=verify_report_approaches(approaches,frames,minimum=0 if factory else 2)
    tracker_epochs=verify_factory_trackers(summary,events,actions,frames) if factory else None
    focuses={r.get('camera',{}).get('director_focus') for r in frames}-{None,'joint_team'}
    require(len(focuses)>=3,'native director did not show multiple search districts')
    return {'quality_tiles':len(tiles),'clear_core_bounds':core['clear_core_bounds'],'clear_core_area':core['clear_core_area'],'air_initial_span':span.tolist(),
        'distant_search_actors':sorted(districts),'continued_search_after_report':sorted(continued),'model_authorized_approach_actors':sorted(set(approached)),
        'native_search_camera_districts':sorted(focuses),'native_tracker_epochs':tracker_epochs,'ground_scope':'modeled visual road corridors; not measured reconstruction' if factory else 'existing reachable supported mesh; no invented connecting floor'}


def verify(root,live=True):
    root=Path(root).resolve();s=json.loads((root/'summary.json').read_text());m=json.loads((root/'manifest.json').read_text());check_summary(s,m,live)
    audit=json.loads((root/'import_audit.json').read_text());require(audit.get('import_invariants_passed'),'native asset import failed')
    verify_ground_actuators(audit,m)
    events=[json.loads(line) for line in (root/'events.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()]
    actions=[e for e in events if e.get('event')=='cooperation_model_action' and e.get('status')=='succeeded']
    require({'begin_search','offer_support','propose_team','accept_team','commit_team'}<={e['name'] for e in actions},'actual model protocol incomplete')
    fault=next(e for e in events if e.get('event')=='cooperation_observation_fault_injected');paused=[e for e in events if e.get('event')=='cooperation_paused' and e['sim_time']>fault['sim_time']]
    require(paused,'no native-run pause after link fault')
    goes=[e for e in events if e.get('event')=='cooperation_go' and e['sim_time']>min(x['sim_time'] for x in paused) and e['proposal']['members']['tracker']!=fault['source']]
    final=s['cooperation']['metrics']['proposal'];require(set(final['members'].values())<={e['agent_id'] for e in goes if e['proposal']==final},'new contract not independently confirmed by all required members')
    deliveries=[e for e in events if e.get('event')=='a2a_neighbor_message'];require({'PROPOSE','ACK','READY','COMMIT','COMMIT_ACK','ABORT','OBS'}<={e.get('kind') for e in deliveries},'required protocol messages not delivered')
    accepts=[e for e in actions if e['name']=='accept_team' and e.get('args',{}).get('proposal_id')==final['id']]
    require(set(final['members'].values())<={e['agent_id'] for e in accepts},'final contract lacks separate member acceptances')
    require(any(e['name']=='commit_team' and e['agent_id']==final['leader'] and e.get('args',{}).get('proposal_id')==final['id'] for e in actions),'final contract lacks model commit')
    require(any(e['name']=='propose_team' and e['agent_id']==final['leader'] and e.get('args')==final['members'] for e in actions),'final membership lacks model proposal')
    responses={(e.get('owner'),e.get('response_id')) for e in events if e.get('event')=='model_response' and e.get('status')=='success' and e.get('mode')=='live'}
    if live:
        require(all(e.get('model_receipt',{}).get('response_id') for e in actions),'empty model response identity')
        require(set(m['robots'])<={e['agent_id'] for e in actions if e['name']=='begin_search'},'each physical robot must have its own actual model start')
        require(all(e.get('model_receipt',{}).get('mode')=='live' and (e['agent_id'],e['model_receipt'].get('response_id')) in responses for e in actions),'protocol action lacks actual successful response receipt')
        require(all(e.get('model_receipt',{}).get('owner')==e['agent_id'] for e in actions),'model identity cross-contamination')
    observations=[e for e in events if e.get('event')=='native_target_observation' and e['observation'].get('ray_hit_path','').startswith('/World/Dynamic/T1')]
    require({fault['source'],final['members']['tracker']}<={e['agent_id'] for e in observations},'both trackers need native frustum/LOS observations')
    proof=s['cooperation'].get('evidence',[]);require(len({e['tracker'] for e in proof})>=2,'native RGB from both tracking epochs required')
    for e in proof:
        p=Path(e['path']).resolve();require(e.get('generated') is False and p.is_relative_to(root) and p.is_file() and hashlib.sha256(p.read_bytes()).hexdigest()==e['sha256'],'invalid native RGB evidence')
    search_report=verify_search(root,s,m,events,actions) if m.get('scene',{}).get('cooperation',{}).get('exploration') else None
    explore=m.get('scene',{}).get('cooperation',{}).get('exploration',{})
    frames=[json.loads(line) for line in (root/'frames.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()] if explore else []
    core_report=verify_clear_core(s,m,events,actions,frames) if explore.get('clear_core') else None
    factory_report=verify_factory_ground(s,m,events,frames) if explore.get('factory_ground') else None
    return {'factory_ground':factory_report,'clear_core':core_report,'search':search_report,'passed':True,'live':live,'native_physics':True,'robots':len(m['robots']),'recording':str(root),'sim_seconds':s['sim_time'],'wall_seconds':s['wall_time'],
            'model_responses':len(responses),'protocol_actions':len(actions),'tracker_before':fault['source'],'tracker_after':final['members']['tracker'],'roles':final['members'],
            'hold_seconds':s['cooperation']['metrics']['hold_seconds'],'hold_displacement':s['cooperation']['metrics']['hold_displacement'],'target_distance':s['target_audit']['distance_m'],
            'surface_guard':s['surface_guard'],'limitations':s['limitations']}

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--recording',required=True);p.add_argument('--output',required=True);p.add_argument('--native-preflight',action='store_true');a=p.parse_args()
    output=Path(a.output)
    if output.exists():raise ValueError('acceptance output exists')
    report=verify(a.recording,not a.native_preflight);output.write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
