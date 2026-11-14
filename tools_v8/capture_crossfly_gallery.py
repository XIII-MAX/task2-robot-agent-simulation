"""Actual ten-body native scene screenshots, with physics frozen between views."""
import argparse,json,traceback
from pathlib import Path
import numpy as np
from closed_loop_v8.isaac_adapter import IsaacAdapter
from closed_loop_v8.geometry import camera_quaternion
from closed_loop_v8.acceptance import validate_mission_assets


def capture(config,output):
    cfg=json.loads(Path(config).read_text());validate_mission_assets(cfg)
    out=Path(output);out.mkdir(parents=True,exist_ok=False);adapter=IsaacAdapter(cfg,out)
    try:
        from pxr import Usd,UsdGeom
        states={a:adapter.state(a) for a in adapter.robots};p=np.array(states['G1']['position'])
        views=[('activity',cfg['camera_eye'],cfg['camera_target']),('ground_context',(p+[0,3,1.4]).tolist(),(p+[0,-.5,.3]).tolist()),
               ('facade',[0,5,1.7],[0,-5,1.7]),('courtyard',[0,14,7],[0,4,0])]
        records=[]
        for name,eye,target in views:
            adapter.camera.set_world_pose(position=np.array(eye),orientation=camera_quaternion(eye,target),camera_axes='usd')
            for _ in range(10):adapter.world.render()
            file=name+'.png';adapter.capture(out/file);records.append({'image':file,'eye':eye,'target':target})
        for actor in adapter.follow_cameras:adapter.capture(out/(actor+'_follow.png'),actor)
        for actor in states:
            np.testing.assert_array_equal(states[actor]['position'],adapter.state(actor)['position'])
        cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render])
        bounds={a:list(cache.ComputeWorldBound(adapter.stage.GetPrimAtPath('/World/Robots/'+a)).ComputeAlignedRange().GetSize()) for a in states}
        result={'scene':cfg['scene_id'],'views':records,'robot_count':len(states),'robots':states,'world_robot_bbox':bounds,
                'camera_changes_moved_robots':False,'model_requests':0,'type':'offline scene and physics inspection; no Agent decisions'}
        (out/'gallery.json').write_text(json.dumps(result,indent=2));print('GALLERY_CAPTURED',len(states),flush=True)
    except BaseException as exc:
        traceback.print_exc();(out/'failure.json').write_text(json.dumps({'error':str(exc)}));raise
    finally:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();capture(a.config,a.output)
