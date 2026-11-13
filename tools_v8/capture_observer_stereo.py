"""Reobserve visible references from recorded observer poses, in source units."""
import argparse
import json
from pathlib import Path
import numpy as np
from closed_loop_v8.geometry import camera_quaternion,quaternion_matrix
from closed_loop_v8.isaac_adapter import IsaacAdapter


def run(index_path,run_dir,observer,output):
    index=json.loads(Path(index_path).read_text());root=Path(run_dir);manifest=json.loads((root/'manifest.json').read_text())
    frames=[json.loads(s) for s in (root/'frames.jsonl').read_text().splitlines()];scale=manifest['scene']['scene_scale']
    selected=[frames[i] for i in sorted({0,len(frames)//4,len(frames)//2,len(frames)-1})]
    out=Path(output);out.mkdir(parents=True,exist_ok=False);bounds=index['bounds_source']
    cfg={'scene_usd':index['visual_usd'],'scene_scale':1.,'scene_translation':index['translation_source'],'scene_orientation':index['orientation'],
         'starts':{},'floor_z':-1000,'hide_ground':True,'render_aa':0,'object_position':[100,100,-1000],
         'camera_eye':[0,0,3],'camera_target':[0,0,0],'resolution':[1920,1080],'require_nurec':True}
    adapter=IsaacAdapter(cfg,out)
    try:
        from pxr import UsdGeom
        UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/TaskMarker')).MakeInvisible();adapter.camera.set_focal_length(1.5)
        baseline=.004;views=[];pairs=[]
        for frame in selected:
            p=np.array(frame['agents'][observer]['position']);eye=(p+[.25,-.32,.18])/scale;target=(p+[0,0,.01])/scale
            q=camera_quaternion(eye,target);r=quaternion_matrix(q)
            for shift in (0,baseline*2):
                start=len(views)
                for sign in (-1,1):
                    camera=eye+r[:,0]*baseline*sign/2+r[:,1]*shift
                    adapter.camera.set_world_pose(position=camera,orientation=q,camera_axes='usd')
                    for _ in range(8):adapter.world.render()
                    image=f'view_{len(views)}.png';adapter.capture(out/image)
                    views.append({'image':image,'eye':camera.tolist(),'rotation':r.tolist(),'recorded_frame':frame['frame']})
                pairs.append([start,start+1])
        meta={'scene_id':index['scene_id'],'source_ply_sha256':index['source_ply_sha256'],'normalized_scene':cfg,
              'intrinsics':np.asarray(adapter.camera.get_intrinsics_matrix()).tolist(),'views':views,'pairs':pairs,'baseline':baseline,
              'roi_xy':bounds,'metric_calibrated':False,'surface_method':'virtual stereo from observer reference views'}
        (out/'capture.json').write_text(json.dumps(meta,indent=2));print('OBSERVER_REFERENCE_CAPTURED',len(pairs),flush=True)
    finally:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--index',required=True);p.add_argument('--run',required=True);p.add_argument('--observer',default='U1');p.add_argument('--output',required=True)
    a=p.parse_args();run(a.index,a.run,a.observer,a.output)
