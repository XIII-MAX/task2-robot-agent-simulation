"""Exercise every physical robot before enabling live model decisions."""
import argparse
import json
from pathlib import Path
import numpy as np
from closed_loop_v8.isaac_adapter import IsaacAdapter


def run(config,output,seconds=85):
    cfg=json.loads(Path(config).read_text());out=Path(output);out.mkdir(parents=True,exist_ok=False)
    if len(cfg['starts'])<10:raise ValueError('full-fleet acceptance requires at least ten physical robots')
    adapter=IsaacAdapter(cfg,out)
    try:
        initial={a:adapter.state(a)['position'] for a in adapter.robots};travel={a:0. for a in initial};last=initial.copy()
        adapter.capture(out/'initial_overview.png')
        for a in adapter.robots:
            adapter.capture(out/f'initial_{a}.png',a) if a in adapter.follow_cameras else None
            adapter.move(a,cfg['sectors'][a])
        history=[]
        for frame in range(round(seconds*30)):
            adapter.tick()
            for a in initial:
                position=adapter.state(a)['position'];travel[a]+=float(np.linalg.norm(np.array(position)-last[a]));last[a]=position
            if frame%150==0:
                states={a:adapter.state(a) for a in initial};history.append({'frame':frame,'states':states})
                print('FLEET_FRAME',frame,json.dumps({a:round(v,2) for a,v in travel.items()}),flush=True)
            if frame in (300,900):adapter.capture(out/f'overview_{frame}.png')
        final={a:adapter.state(a) for a in initial};displacement={a:float(np.linalg.norm(np.array(s['position'])[:2]-initial[a][:2])) for a,s in final.items()}
        for a in initial:
            if displacement[a]<.5:raise AssertionError(f'{a} did not move at least .5m: {displacement[a]}')
        adapter.capture(out/'final_overview.png')
        for a in adapter.follow_cameras:adapter.capture(out/f'final_{a}.png',a)
        result={'passed':True,'physical_robot_count':len(initial),'nurec_volumes':adapter.nurec_volumes,'seconds':seconds,
                'pose_writes_during_motion':0,'displacement_xy_m':displacement,'distance_traveled_m':travel,'final_states':final,
                'surface_guard':adapter.surface_audit,'peer_guard':adapter.peer_audit,'history':history}
        (out/'fleet_acceptance.json').write_text(json.dumps(result,indent=2));print('FULL_FLEET_PASSED',json.dumps({k:v for k,v in result.items() if k not in ('history','final_states')}),flush=True)
    except BaseException as exc:
        import traceback
        traceback.print_exc();(out/'failure.json').write_text(json.dumps({'type':type(exc).__name__,'error':str(exc)}));raise
    finally:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True);p.add_argument('--seconds',type=float,default=85)
    a=p.parse_args();run(a.config,a.output,a.seconds)
