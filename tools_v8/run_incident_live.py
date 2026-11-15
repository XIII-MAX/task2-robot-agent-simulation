"""Run an already-preflighted incident scenario through the real operator console."""
import argparse,hashlib,json,os,subprocess,time
from pathlib import Path
from urllib.request import Request,urlopen
from tools_v8.launch_demo import resolve_scene_index
from tools_v8.verify_incident_run import verify
from tools_v8.export_incident_demo import export


def run(index,preflight,video,attach_run=None):
    project=Path(__file__).resolve().parents[1];index=Path(index).resolve();config=Path(resolve_scene_index(index));cfg=json.loads(config.read_text())
    check=json.loads(Path(preflight).read_text())
    if not check.get('passed') or check.get('scene_config_sha256')!=hashlib.sha256(config.read_bytes()).hexdigest():raise ValueError('matching native physical preflight is required')
    if not cfg.get('incident'):raise ValueError('not an incident mission')
    catalog_path=project/'config/scenes.json';previous_catalog=catalog_path.read_bytes();catalog=json.loads(previous_catalog)
    entry={'id':'scene002_incident_demo','label':'scene_002 · 全场巡检与异常闭环演示','index':str(index),
           'description':'十实体、实际模型分派、仿真注入异常与近距复核；完成后恢复巡检。尺度未实测。'}
    catalog['scenes']=[e for e in catalog['scenes'] if e['id']!=entry['id']]+[entry]
    original=json.loads((project/'config/platform.json').read_text())['scene_index'];native_success=False;run_id=None
    def request(route,body=None):
        req=Request('http://127.0.0.1:31880'+route,data=None if body is None else json.dumps(body).encode(),headers={'Content-Type':'application/json'})
        with urlopen(req,timeout=20) as response:return json.load(response)
    def restart(selected):
        subprocess.run(['bash',str(project/'tools_v8/stop_console.sh')],cwd=project,check=True)
        environment=dict(os.environ,TASK2_SCENE_INDEX=str(selected),DISPLAY=os.environ.get('DISPLAY',':1'),XAUTHORITY=os.environ.get('XAUTHORITY','/home/batchcom/.Xauthority'))
        subprocess.run(['bash',str(project/'tools_v8/start_console.sh')],cwd=project,env=environment,check=True)
    try:
        if attach_run:
            state=request('/api/state')
            if state.get('run_id')!=attach_run:raise ValueError('current console run differs from requested attachment')
            if not (project/'runs'/attach_run/'recording/manifest.json').is_file():raise ValueError('attached run has no native recording manifest')
            run_id=attach_run
        else:
            catalog_path.write_text(json.dumps(catalog,ensure_ascii=False,indent=2));restart(index)
            deadline=time.monotonic()+300
            while time.monotonic()<deadline:
                state=request('/api/state')
                if state['phase']=='ready':break
                if state['phase']=='failed':raise RuntimeError('native scene prewarm failed')
                time.sleep(.5)
            else:raise TimeoutError('native prewarm timeout')
            start=request('/api/start',{'scene':entry['id'],'mission':cfg['mission']});run_id=start['run_id']
        last_print=0.
        deadline=time.monotonic()+cfg['wall_time_budget_seconds']+120
        while time.monotonic()<deadline:
            state=request('/api/state');frame=state.get('frame') or {};mission=frame.get('incident_mission') or {}
            if state.get('run_id')!=run_id:raise RuntimeError('console switched to another run')
            if time.monotonic()-last_print>=20:
                progress={'run_id':run_id,'phase':state['phase'],'sim_time':frame.get('sim_time'),'incident_phase':mission.get('phase'),
                    'patrol':{k:state.get('patrol',{}).get(k) for k in ('visited','total','coverage')},'model_responses':state.get('decision_count')}
                print('LIVE_INCIDENT_PROGRESS',json.dumps(progress),flush=True);last_print=time.monotonic()
            if state['phase']=='completed':break
            if state['phase'] in ('failed','stopped','incomplete'):raise RuntimeError('mission did not complete: '+state['phase'])
            time.sleep(1)
        else:raise TimeoutError('full incident mission wall-time exhausted')
        recording=project/'runs'/run_id/'recording';report=verify(recording)
        (recording/'incident_acceptance.json').write_text(json.dumps(report,indent=2));native_success=True
        (project/'config/platform.json').write_text(json.dumps({'scene_index':str(index)},indent=2))
        film=export(recording,video);print('FULL_LIVE_INCIDENT_DEMO_COMPLETE',json.dumps(film),flush=True);return film
    except BaseException:
        if not native_success and not attach_run:
            catalog_path.write_bytes(previous_catalog);restart(original)
        raise


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('scene-index','preflight','video'):p.add_argument('--'+key,required=True)
    p.add_argument('--attach-run',help='Monitor/verify an existing current run without restarting physics or submitting another model task')
    a=p.parse_args();run(a.scene_index,a.preflight,a.video,a.attach_run)
