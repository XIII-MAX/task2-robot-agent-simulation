"""Native physics/visibility/inspection test. No model calls; never a live-Agent demo."""
import argparse,hashlib,json,time
from pathlib import Path
import numpy as np
from tools_v8.launch_demo import resolve_scene_index
from closed_loop_v8.isaac_adapter import IsaacAdapter
from closed_loop_v8.skills import SkillGateway
from closed_loop_v8.incident import IncidentMission
from closed_loop_v8.presentation import build_tasks
from closed_loop_v8.run_demo import EventLog


def preflight(index,output):
    config_path=Path(resolve_scene_index(index));source_digest=hashlib.sha256(config_path.read_bytes()).hexdigest()
    cfg=json.loads(config_path.read_text());cfg.update(active_gpu=1,resolution=[960,540],interactive_view=False)
    cfg['incident']=dict(cfg['incident'],activate_at=2.)
    out=Path(output);out.mkdir(parents=True,exist_ok=False);log=EventLog(out/'events.jsonl');adapter=IsaacAdapter(cfg,out)
    gateway=SkillGateway(adapter,{},cfg['bounds'],operation_range=cfg['inspection_range'],ground_reference_z=cfg['ground_reference_z'],altitude_range=cfg['altitude_range'],arrival=.12)
    mission=IncidentMission(cfg,adapter,gateway,build_tasks(cfg,cfg['mission']),log)
    observer=None;responder=None;current=None;stage='discover';peak=0.;started=time.perf_counter()
    def submit(actor,skill,args):
        result=gateway.submit(actor,{'agent_id':actor,'action_id':f'preflight-{actor}-{skill}','epoch':gateway.epochs[actor],'skill':skill,'args':args})
        if result['status'] in ('rejected','failed'):raise RuntimeError(result)
        return result
    try:
        u='U5';p=np.array(cfg['starts'][u]);target=p+[40,0,0]
        if not adapter.surface_map.aerial_is_safe(target[:2]):target=p+[-40,0,0]
        adapter.move(u,target.tolist())
        for frame in range(240*30):
            gateway.update(frame/30);mission.tick(frame/30)
            peak=max(peak,float(np.linalg.norm(adapter.state(u)['velocity'][:2])))
            if observer is None:
                for actor in cfg['starts']:
                    if actor.startswith('U') and mission.observe(actor):observer=actor;break
                if frame>600 and observer is None:raise AssertionError('actual UAV frustum/PhysX query did not discover the incident')
            if observer and responder is None:
                candidates=mission.candidates(refresh=True)
                if not candidates:raise AssertionError('no actual ground responder has a safe approach')
                responder=candidates[0]['actor'];submit(observer,'assign_response',{'object_id':mission.id,'responder':responder})
                if observer==u:adapter.move(u,target.tolist())
                current=submit(responder,'navigate',{'target':gateway.objects[mission.id]['approach_position']});stage='approach'
            if current and gateway.get(responder,current['action_id'])['status']!='running':
                result=gateway.get(responder,current['action_id'])
                if result['status']!='succeeded':raise AssertionError(result)
                if stage=='approach':current=submit(responder,'verify',{'object_id':mission.id});stage='verify'
                elif stage=='verify':current=submit(responder,'isolate',{'object_id':mission.id});stage='isolate'
                elif stage=='isolate' and frame>=750:break
            adapter.sensor_time=frame/30;adapter.tick()
            if frame%150==0:print('INCIDENT_PHYSICAL_PREFLIGHT',round(frame/30,1),stage,observer,responder,flush=True)
        if mission.obj['status']!='contained':raise AssertionError('native incident preflight did not close the anomaly loop')
        if not 1.8<=peak<=cfg['aerial_speed']+.5:raise AssertionError(f'configured flight speed was not safely exercised: {peak}')
        adapter.capture(out/'final_overview.png')
        result={'passed':True,'mode':'physical_preflight_no_model_calls','model_calls':0,'full_patrol_completed':False,'scene_config_sha256':source_digest,
            'observer':observer,'responder':responder,'flight_peak_xy_speed_m_s':peak,'wall_seconds':time.perf_counter()-started,
            'incident':mission.snapshot(),'surface_guard':adapter.surface_audit,'peer_guard':adapter.peer_audit,'pose_writes_during_motion':0}
        (out/'acceptance.json').write_text(json.dumps(result,indent=2));print('INCIDENT_NATIVE_PREFLIGHT_COMPLETE',flush=True)
    except BaseException as exc:
        (out/'failure.json').write_text(json.dumps({'type':type(exc).__name__,'error':str(exc)}));raise
    finally:log.close();adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--scene-index',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();preflight(a.scene_index,a.output)
