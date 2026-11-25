"""Fixed-camera raw/hybrid/native baselines; never changes production assets."""
import argparse,copy,json,time
from pathlib import Path
import numpy as np
from closed_loop_v8.geometry import camera_quaternion,quaternion_matrix
from closed_loop_v8.physical_contract import environment_alignment


def capture(config,raw_usdz,output,experiment=None):
    from closed_loop_v8.isaac_adapter import IsaacAdapter
    plan=json.loads(Path(experiment).read_text(encoding='utf-8')) if experiment else {}
    cfg=json.loads(Path(config).read_text());cfg.update(starts={},sectors={},follow_camera_agents=[],active_gpu=1,
        resolution=[768,512],require_surface_guard=False,render_aa=0,interactive_view=False)
    out=Path(output);out.mkdir(parents=True,exist_ok=False);adapter=IsaacAdapter(cfg,out)
    try:
        from isaacsim.core.utils.stage import add_reference_to_stage
        from pxr import UsdGeom,Gf
        marker=adapter.stage.GetPrimAtPath('/World/TaskMarker')
        if marker:UsdGeom.Imageable(marker).MakeInvisible()
        raw=add_reference_to_stage(raw_usdz,'/World/RawBaseline');xf=UsdGeom.Xformable(raw);xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*cfg['scene_translation']));q=cfg['scene_orientation']
        xf.AddOrientOp().Set(Gf.Quatf(q[0],Gf.Vec3f(*q[1:])));xf.AddScaleOp().Set(Gf.Vec3f(cfg['scene_scale']))
        hybrid=adapter.stage.GetPrimAtPath('/World/Reconstruction');terrain=adapter.stage.GetPrimAtPath('/World/Collision/Terrain')
        alignment=environment_alignment(cfg);records=[]
        cameras=[('courtyard_a',[200,-130,20],[205,-70,1],'condition'),('courtyard_b',[202,-130,20],[205,-70,1],'consistency_only'),
            ('courtyard_c',[198,-130,20],[205,-70,1],'consistency_only'),
            ('ground_a',[272,225,-8],[279,229,-9.5],'condition'),('ground_b',[272.5,225,-8],[279,229,-9.5],'consistency_only'),
            ('north_a',[230,680,52],[230,710,34],'condition'),('north_b',[232,680,52],[230,710,34],'consistency_only')]
        if plan:
            cameras=plan['views']
        for mode in ('raw_native','hybrid_native'):
            for prim,visible in ((raw,mode=='raw_native'),(hybrid,mode=='hybrid_native'),(terrain,mode=='hybrid_native')):
                if prim:UsdGeom.Imageable(prim).MakeVisible() if visible else UsdGeom.Imageable(prim).MakeInvisible()
            folder=out/mode;folder.mkdir()
            for name,eye,target,split in cameras:
                eye=np.array(eye,float);target=np.array(target,float);q=camera_quaternion(eye,target)
                adapter.camera.set_world_pose(position=eye,orientation=q,camera_axes='usd')
                for _ in range(8):adapter.world.render()
                adapter.capture(folder/(name+'.png'))
                if mode=='raw_native':
                    rcv=quaternion_matrix(q)@np.diag([1.,-1.,-1.]);rsource=alignment.rotation.T@rcv;esource=alignment.inverse(eye)
                    w2c=np.eye(4);w2c[:3,:3]=rsource.T;w2c[:3,3]=-rsource.T@esource
                    records.append({'id':name,'eye_world':eye.tolist(),'target_world':target.tolist(),'orientation_usd_wxyz':q.tolist(),
                        'intrinsics':adapter.camera.get_intrinsics_matrix().tolist(),'resolution':[768,512],
                        'source_world_to_camera_opencv':w2c.tolist(),'split':split,'real_ground_truth':False})
                print('BLUR_BASELINE',mode,name,flush=True)
        manifest={'scene_id':cfg['scene_id'],'source_ply_sha256':cfg['source_ply_sha256'],'raw_usdz':raw_usdz,
            'production_config':config,'alignment':alignment.to_dict(),'views':records,
            'camera_pose_origin':'designed virtual cameras; not recovered training poses','real_training_images_available':False,
            'real_camera_poses_available':False,'real_rgb_or_depth_gt_available':False,
            'scope':'fixed native raw/hybrid comparison; not independently measured reconstruction accuracy','model_calls':0}
        if plan:
            manifest.update(roi_world_boxes=plan['roi_world_boxes'],consistency_pairs=plan['consistency_pairs'])
        (out/'manifest.json').write_text(json.dumps(manifest,indent=2));print('BLUR_BASELINE_CAPTURE_COMPLETE',flush=True)
    finally:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--raw-usdz',required=True);p.add_argument('--output',required=True)
    p.add_argument('--experiment')
    a=p.parse_args();capture(a.config,a.raw_usdz,a.output,a.experiment)
