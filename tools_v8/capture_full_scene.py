"""Capture every indexed tile in one Isaac process and one normalized frame."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from closed_loop_v8.geometry import camera_quaternion,quaternion_matrix
from closed_loop_v8.isaac_adapter import IsaacAdapter


def run(index_path,output,gpu=0):
    index=json.loads(Path(index_path).read_text());out=Path(output);out.mkdir(parents=True,exist_ok=True)
    bounds=index['bounds_source'];cx,cy=(bounds[0]+bounds[1])/2,(bounds[2]+bounds[3])/2;span=max(bounds[1]-bounds[0],bounds[3]-bounds[2])
    cfg={'scene_usd':index['visual_usd'],'scene_scale':1.,'scene_translation':index['translation_source'],
         'scene_orientation':index['orientation'],'starts':{},'floor_z':-1000,'hide_ground':True,'render_aa':0,
         'object_position':[100,100,-1000],'camera_eye':[cx-span*.6,cy-span*.8,span*.8],'camera_target':[cx,cy,0],
         'resolution':[1024,768],'require_nurec':True,'active_gpu':gpu}
    adapter=IsaacAdapter(cfg,out);records=[];started=time.monotonic()
    try:
        from pxr import UsdGeom
        UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/TaskMarker')).MakeInvisible()
        for _ in range(12):adapter.world.render()
        adapter.capture(out/'full_overview.png')
        intrinsics=adapter.camera.get_intrinsics_matrix().tolist()
        for tile in sorted(index['tiles'],key=lambda t:-t['point_count']):
            folder=out/tile['tile_id'];folder.mkdir(exist_ok=True)
            if (folder/'capture.json').exists():records.append({'tile_id':tile['tile_id'],'status':'cached'});continue
            width=tile['width'];height=width*1.4;baseline=.07*height
            center=np.array([*tile['center'],tile['z_low']]);poses=[]
            for shift in (0,baseline*1.5):
                for sign in (-1,1):poses.append((center+[sign*baseline/2,shift,height],np.array([1.,0,0,0])))
            base=center+width*np.array([-1.1,-1.5,1.6]);target=center+[0,0,width*.1]
            q=camera_quaternion(base,target);r=quaternion_matrix(q)
            for sign in (-1,1):poses.append((base+r[:,0]*baseline/2*sign,q))
            views=[];means=[]
            for i,(eye,q) in enumerate(poses):
                adapter.camera.set_world_pose(position=np.asarray(eye),orientation=q,camera_axes='usd')
                for _ in range(5):adapter.world.render()
                filename=f'view_{i}.png';adapter.capture(folder/filename);means.append(float(adapter.rgb().mean()))
                views.append({'image':filename,'eye':np.asarray(eye).tolist(),'rotation':quaternion_matrix(q).tolist()})
            roi=[tile['origin'][0],tile['origin'][0]+width,tile['origin'][1],tile['origin'][1]+width]
            data={'scene_id':index['scene_id'],'tile_id':tile['tile_id'],'source_ply_sha256':index['source_ply_sha256'],
                  'normalized_scene':cfg,'intrinsics':intrinsics,'views':views,'pairs':[[0,1],[2,3],[4,5]],
                  'baseline':baseline,'roi_xy':roi,'metric_calibrated':False,'surface_method':'virtual RGB stereo in shared normalized frame'}
            (folder/'capture.json').write_text(json.dumps(data,indent=2));record={'tile_id':tile['tile_id'],'status':'captured','mean_rgb':float(np.mean(means))}
            records.append(record);(out/'capture_progress.json').write_text(json.dumps({'expected':len(index['tiles']),'records':records,'wall_seconds':time.monotonic()-started},indent=2))
            print('FULL_TILE_CAPTURED',len(records),len(index['tiles']),tile['tile_id'],round(time.monotonic()-started,1),flush=True)
        (out/'capture_complete.json').write_text(json.dumps({'scene_id':index['scene_id'],'expected_tiles':len(index['tiles']),'captured_tiles':len(records),'records':records},indent=2))
        print('FULL_SCENE_CAPTURE_COMPLETE',len(records),flush=True)
    except BaseException as exc:
        import traceback
        traceback.print_exc();(out/'failure.json').write_text(json.dumps({'error':str(exc)}));raise
    finally:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--index',required=True);p.add_argument('--output',required=True)
    p.add_argument('--gpu',type=int,default=0);a=p.parse_args();run(a.index,a.output,a.gpu)
