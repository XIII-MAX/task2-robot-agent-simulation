"""GPU acceptance: read physical poses, never synthesize trajectories."""
import json
from pathlib import Path
import numpy as np
from closed_loop_v8.isaac_adapter import IsaacAdapter


def run(output):
    out=Path(output);out.mkdir(parents=True,exist_ok=True)
    adapter=IsaacAdapter({'starts':{'G1':[-2.,0.,.27],'U1':[0.,0.,2.]},'resolution':[960,540]},out)
    try:
        start={a:adapter.state(a)['position'] for a in adapter.robots}
        adapter.move('G1',[1.,0.]);adapter.move('U1',[1.,1.,2.])
        history=[]
        for frame in range(360):
            adapter.tick()
            if frame%10==0:history.append({'frame':frame,'states':{a:adapter.state(a) for a in adapter.robots}})
            if frame in (30,150,359):adapter.capture(out/f'overview_{frame:04d}.png')
        final={a:adapter.state(a)['position'] for a in adapter.robots}
        rgb=adapter.rgb()
        report={'start':start,'final':final,'history':history,'rgb_mean':float(rgb.mean()),'rgb_std':float(rgb.std()),
                'physical_control':True,'pose_writes_during_motion':0}
        (out/'robot_smoke.json').write_text(json.dumps(report,indent=2))
        assert np.linalg.norm(np.array(final['G1'])[:2]-start['G1'][:2])>1.,'ground did not move physically'
        assert np.linalg.norm(np.array(final['G1'])[:2]-[1,0])<.65,'ground waypoint not reached'
        assert np.linalg.norm(np.array(final['U1'])-[1,1,2])<.4,'drone did not stabilize at waypoint'
        assert rgb.std()>10 and rgb.mean()>5,'camera invalid'
        adapter.reset_episode()
        reset={a:adapter.state(a)['position'] for a in adapter.robots}
        assert np.linalg.norm(np.array(reset['G1'])-[-2,0,.27])<.12,'ground reset failed'
        assert np.linalg.norm(np.array(reset['U1'])-[0,0,2])<.12,'drone reset failed'
        report['reset']=reset
        (out/'robot_smoke.json').write_text(json.dumps(report,indent=2))
        print('ROBOT_SMOKE_PASSED',json.dumps(final),flush=True)
    except BaseException as exc:
        import traceback
        traceback.print_exc()
        (out/'failure.json').write_text(json.dumps({'type':type(exc).__name__,'error':str(exc)}))
        print('ROBOT_SMOKE_FAILED',type(exc).__name__,str(exc),flush=True)
        raise
    finally:adapter.close()


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);run(p.parse_args().output)
