"""Capture rectified RGB pairs in normalized scene units, without physical props."""
import argparse
import json
from pathlib import Path
import numpy as np
from closed_loop_v8.isaac_adapter import IsaacAdapter
from closed_loop_v8.geometry import camera_quaternion,quaternion_matrix


def run(config,output):
    seed=json.loads(Path(config).read_text());out=Path(output);out.mkdir(parents=True,exist_ok=False)
    scale=float(seed['scene_scale']);bounds=np.array(seed['bounds'])/scale
    cx,cy=(bounds[0]+bounds[1])/2,(bounds[2]+bounds[3])/2
    ground=seed['ground_reference_z']/scale;height=max(bounds[1]-bounds[0],bounds[3]-bounds[2])*2.2
    baseline=.07*height
    cfg={'scene_usd':seed['scene_usd'],'scene_scale':1.,'scene_translation':(np.array(seed['scene_translation'])/scale).tolist(),
         'scene_orientation':seed['scene_orientation'],'starts':{},'floor_z':-1000,'hide_ground':True,
         'object_position':[100,100,-1000],'camera_eye':[cx,cy,ground+height],'camera_target':[cx,cy,ground],
         'resolution':[1280,960],'require_nurec':True}
    adapter=IsaacAdapter(cfg,out)
    try:
        from pxr import UsdGeom
        UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/TaskMarker')).MakeInvisible()
        views=[];poses=[]
        for delta in [(-baseline/2,0),(baseline/2,0),(-baseline/2,baseline*1.5),(baseline/2,baseline*1.5)]:
            poses.append((np.array([cx+delta[0],cy+delta[1],ground+height]),np.array([1.,0,0,0])))
        extent=height/2.2;center=np.array([cx,cy,ground])
        base=center+extent*np.array([-1.1,-2.6,2.8]);target=center+extent*np.array([.7,-.2,.7])
        q=camera_quaternion(base,target);rotation=quaternion_matrix(q)
        for shift in (0,baseline*1.5):
            for sign in (-1,1):poses.append((base+rotation[:,0]*baseline/2*sign+rotation[:,1]*shift,q))
        for index,(eye,q) in enumerate(poses):
            adapter.camera.set_world_pose(position=eye,orientation=q,camera_axes='usd')
            for _ in range(20):adapter.world.render()
            filename=f'view_{index}.png';adapter.capture(out/filename)
            views.append({'image':filename,'eye':eye.tolist(),'rotation':quaternion_matrix(q).tolist()})
        intrinsics=adapter.camera.get_intrinsics_matrix()
        data={'normalized_scene':cfg,'intrinsics':np.asarray(intrinsics).tolist(),'views':views,
              'pairs':[[0,1],[2,3],[4,5],[6,7]],'baseline':baseline,'roi_xy':bounds.tolist(),
              'seed_scale_used_only_to_normalize_coordinates':scale,
              'scale_estimate':None,'metric_calibrated':False,'surface_method':'virtual stereo RGB; no NuRec depth assumed'}
        (out/'capture.json').write_text(json.dumps(data,indent=2));print('STEREO_CAPTURED',json.dumps(data),flush=True)
    except BaseException as exc:
        import traceback
        traceback.print_exc();(out/'failure.json').write_text(json.dumps({'error':str(exc)}));raise
    finally:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True);a=p.parse_args();run(a.config,a.output)
