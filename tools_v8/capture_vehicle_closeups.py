"""Observe proposed cars from scale-invariant low oblique stereo viewpoints."""
import argparse
import json
from pathlib import Path
import numpy as np
from closed_loop_v8.geometry import camera_quaternion,quaternion_matrix
from closed_loop_v8.scale_references import merge_proposals
from closed_loop_v8.isaac_adapter import IsaacAdapter


def run(index_path,report_path,output):
    index=json.loads(Path(index_path).read_text());report=json.loads(Path(report_path).read_text())
    proposals=merge_proposals([c for view in report['views'] for c in view['cars']])[:12]
    if not proposals:raise ValueError('no reference candidates to refine')
    out=Path(output);out.mkdir(parents=True,exist_ok=False)
    cfg={'scene_usd':index['visual_usd'],'scene_scale':1.,'scene_translation':index['translation_source'],'scene_orientation':index['orientation'],
         'starts':{},'floor_z':-1000,'hide_ground':True,'render_aa':0,'object_position':[100,100,-1000],
         'camera_eye':[0,0,3],'camera_target':[0,0,0],'resolution':[1536,1024],'require_nurec':True}
    adapter=IsaacAdapter(cfg,out)
    try:
        from pxr import UsdGeom
        UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/TaskMarker')).MakeInvisible()
        baseline=float(np.median([p['length_source'] for p in proposals])*.1);views=[];pairs=[]
        for proposal in proposals:
            center=np.array(proposal['center_source']);length=proposal['length_source']
            for angle in (-np.pi/2,-np.pi/3,-2*np.pi/3):
                eye=center+length*np.array([3*np.cos(angle),3*np.sin(angle),2]);q=camera_quaternion(eye,center);r=quaternion_matrix(q);start=len(views)
                for sign in (-1,1):
                    camera=eye+r[:,0]*baseline*sign/2;adapter.camera.set_world_pose(position=camera,orientation=q,camera_axes='usd')
                    for _ in range(8):adapter.world.render()
                    image=f'view_{len(views)}.png';adapter.capture(out/image);views.append({'image':image,'eye':camera.tolist(),'rotation':r.tolist()})
                pairs.append([start,start+1])
        meta={'scene_id':index['scene_id'],'source_ply_sha256':index['source_ply_sha256'],'normalized_scene':cfg,
              'intrinsics':np.asarray(adapter.camera.get_intrinsics_matrix()).tolist(),'views':views,'pairs':pairs,'baseline':baseline,
              'roi_xy':index['bounds_source'],'metric_calibrated':False,'surface_method':'low oblique virtual RGB stereo','refined_proposals':proposals}
        (out/'capture.json').write_text(json.dumps(meta,indent=2));print('VEHICLE_CLOSEUPS_CAPTURED',len(pairs),flush=True)
    finally:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--index',required=True);p.add_argument('--report',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();run(a.index,a.report,a.output)
