"""Native same-camera car/robot comparison and USD transform/unit audit."""
import argparse
import json
from pathlib import Path
import numpy as np
from closed_loop_v8.isaac_adapter import IsaacAdapter


def run(index_path,evidence_path,scale,output,activity_asset=None):
    index=json.loads(Path(index_path).read_text());evidence=json.loads(Path(evidence_path).read_text());reference=evidence['objects'][0]
    car=np.array(reference['center_source']);anchor=car+np.array([0,-reference['length_source']*1.2,0])
    root=Path(evidence['capture']);points=[]
    for file in sorted(root.glob('surface_*.npz')):
        with np.load(file) as d:
            xyz=d['xyz'][d['valid']];near=np.linalg.norm(xyz[:,:2]-anchor[:2],axis=1)<reference['length_source']*.12
            if near.any():points.append(xyz[near,2])
    if not points:raise ValueError('reference comparison has no observed road under robot')
    floor=float(np.median(np.concatenate(points)));anchor[2]=floor
    cfg={'scene_usd':index['visual_usd'],'scene_scale':scale,'scene_orientation':index['orientation'],
         'scene_translation':(np.array(index['translation_source'])*scale).tolist(),'starts':{'G1':[*(anchor[:2]*scale),floor*scale+.29]},
         'floor_z':floor*scale,'hide_ground':True,'object_position':[0,0,-1000],'follow_camera_agents':[],
         'camera_eye':((car+[-.06,-.11,.12])*scale).tolist(),'camera_target':((car+[0,-.03,0])*scale).tolist(),
         'resolution':[1280,960],'require_nurec':True}
    out=Path(output);out.mkdir(parents=True,exist_ok=False)
    if activity_asset:
        hx,hy=.0325,.025;bounds=[anchor[0]-hx,anchor[0]+hx,anchor[1]-hy,anchor[1]+hy]
        vertices=np.array([[bounds[0],bounds[2],floor],[bounds[1],bounds[2],floor],[bounds[0],bounds[3],floor],[bounds[1],bounds[3],floor]],np.float32)*scale
        terrain=out/'comparison_ground.npz';np.savez_compressed(terrain,vertices=vertices,faces=np.array([[0,1,2],[2,1,3]],np.int32),colors=np.full((4,3),.7,np.float32))
        cfg.update(scene_usd=str(Path(activity_asset).resolve()),terrain_npz=str(terrain),terrain_visible=True,terrain_emissive=True,
                   gaussian_activity_exclusion={'bounds_source':bounds,'purpose':'common normalized comparison ground exclusion'},floor_z=floor*scale-5)
    adapter=IsaacAdapter(cfg,out)
    try:
        from pxr import UsdGeom,Usd
        UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/TaskMarker')).MakeInvisible()
        for _ in range(40):adapter.tick()
        adapter.capture(out/'comparison.png')
        cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render']);robot=adapter.stage.GetPrimAtPath('/World/Robots/G1')
        dims=list(cache.ComputeWorldBound(robot).ComputeAlignedRange().GetSize())
        transform=lambda path:np.asarray(UsdGeom.Xformable(adapter.stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
        scene_scales=np.linalg.svd(transform('/World/Reconstruction')[:3,:3],compute_uv=False).tolist()
        robot_scales=np.linalg.svd(transform('/World/Robots/G1')[:3,:3],compute_uv=False).tolist()
        assert UsdGeom.GetStageMetersPerUnit(adapter.stage)==1 and UsdGeom.GetStageUpAxis(adapter.stage)=='Z'
        np.testing.assert_allclose(scene_scales,[scale]*3,rtol=1e-5);np.testing.assert_allclose(robot_scales,[1]*3,rtol=1e-5)
        assert .6<dims[0]<.75 and .6<dims[2]<.75
        report={'scene_scale':scale,'stage_meters_per_unit':1.,'up_axis':'Z','robot_world_bbox_m':dims,'robot_root_scale':robot_scales,
                'scene_root_scale':scene_scales,'reference_vehicle_length_at_this_scale_m':reference['length_source']*scale,
                'nominal_vehicle_category_prior_m':4.5,'same_source_camera':True,'road_z_source':floor,
                'metric_calibrated':False,'shared_ground_comparison':bool(activity_asset),'purpose':'static native scale comparison, not a navigation test'}
        (out/'audit.json').write_text(json.dumps(report,indent=2));print('SCALE_AUDIT',json.dumps(report),flush=True)
    finally:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--index',required=True);p.add_argument('--scale-evidence',required=True);p.add_argument('--scale',type=float,required=True);p.add_argument('--output',required=True);p.add_argument('--activity-asset')
    a=p.parse_args();run(a.index,a.scale_evidence,a.scale,a.output,a.activity_asset)
