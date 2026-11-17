"""Fail-closed native joint-task acceptance, separate from mock model preflight."""
import argparse,hashlib,json
from pathlib import Path

def require(condition,message):
    if not condition:raise ValueError(message)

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


def verify(root,live=True):
    root=Path(root).resolve();s=json.loads((root/'summary.json').read_text());m=json.loads((root/'manifest.json').read_text());check_summary(s,m,live)
    audit=json.loads((root/'import_audit.json').read_text());require(audit.get('import_invariants_passed'),'native asset import failed')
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
    return {'search':search_report,'passed':True,'live':live,'native_physics':True,'robots':len(m['robots']),'recording':str(root),'sim_seconds':s['sim_time'],'wall_seconds':s['wall_time'],
            'model_responses':len(responses),'protocol_actions':len(actions),'tracker_before':fault['source'],'tracker_after':final['members']['tracker'],'roles':final['members'],
            'hold_seconds':s['cooperation']['metrics']['hold_seconds'],'hold_displacement':s['cooperation']['metrics']['hold_displacement'],'target_distance':s['target_audit']['distance_m'],
            'surface_guard':s['surface_guard'],'limitations':s['limitations']}

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--recording',required=True);p.add_argument('--output',required=True);p.add_argument('--native-preflight',action='store_true');a=p.parse_args()
    output=Path(a.output)
    if output.exists():raise ValueError('acceptance output exists')
    report=verify(a.recording,not a.native_preflight);output.write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
