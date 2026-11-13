"""Independent local physics evidence: support, wall, opening, dynamic push, flight."""
import argparse
import json
from pathlib import Path
import numpy as np
from closed_loop_v8.isaac_adapter import IsaacAdapter


def run(config,output):
    cfg=json.loads(Path(config).read_text());out=Path(output);out.mkdir(parents=True,exist_ok=False)
    floor=cfg['ground_reference_z'];box=cfg['dynamic_boxes'][0]['center'];wall_y=cfg['collision_boxes'][0]['center'][1]
    gap_x=cfg['starts']['G1'][0]
    # Two genuine wheel-driven trials in different lanes, no root pose writes.
    cfg['starts']={'G1':[box[0],wall_y-3.5,floor+.29],
                   'G2':[gap_x,wall_y-3.5,floor+.29],
                   'U1':[box[0]-1,wall_y-3,floor+2]}
    adapter=IsaacAdapter(cfg,out)
    try:
        from pxr import UsdGeom,Usd,Sdf
        import omni.physx
        query=omni.physx.get_physx_scene_query_interface()
        ray=query.raycast_closest((box[0]+.7,wall_y-2,floor+3),(0.,0.,-1.),5.)
        assert ray['hit'],'collision proxy ray missed'
        assert abs(float(ray['distance'])-3)<.04,('proxy ray distance',ray)
        before=adapter.dynamic_objects['PushBox'].get_world_poses()[0][0].copy()
        adapter.move('G1',[box[0],wall_y+2]);adapter.move('G2',[gap_x,wall_y+2])
        adapter.move('U1',[box[0]-1,wall_y-1,floor+3])
        history=[]
        for frame in range(600):
            adapter.tick()
            if frame%15==0:
                history.append({'frame':frame,'states':{a:adapter.state(a) for a in adapter.robots},
                                'box':adapter.dynamic_objects['PushBox'].get_world_poses()[0][0].tolist()})
            if frame in (0,150,300,599):adapter.capture(out/f'physics_{frame:04d}.png')
        final={a:adapter.state(a) for a in adapter.robots};after=adapter.dynamic_objects['PushBox'].get_world_poses()[0][0]
        g1=final['G1']['position'];g2=final['G2']['position'];u=final['U1']['position']
        assert g1[1]<wall_y-.25,('wall crossed',g1)
        assert g1[1]>cfg['starts']['G1'][1]+.5,('blocked before reaching wall',g1)
        assert np.linalg.norm(np.array(g2[:2])-[gap_x,wall_y+2])<.45,('opening not traversed',g2)
        assert np.linalg.norm(after[:2]-before[:2])>.15,('dynamic box did not move',before,after)
        assert abs(g2[2]-(floor+.250943615))<.13,('ground contact unstable',g2)
        assert np.linalg.norm(np.array(u)-[box[0]-1,wall_y-1,floor+3])<.3,('hover failed',u)
        assert UsdGeom.GetStageMetersPerUnit(adapter.stage)==1 and UsdGeom.GetStageUpAxis(adapter.stage)=='Z'
        adapter.stage.GetRootLayer().Export(str(out/'simulation.usda'))
        for name,paths in [('scene_collision',['/World/Collision','/World/PhysicsMaterial']),('scene_dynamic',['/World/Dynamic','/World/PhysicsMaterial','/World/Materials'])]:
            target=Usd.Stage.CreateNew(str(out/(name+'.usda')));UsdGeom.SetStageMetersPerUnit(target,1.);UsdGeom.SetStageUpAxis(target,'Z');UsdGeom.Xform.Define(target,'/World')
            for path in paths:Sdf.CopySpec(adapter.stage.GetRootLayer(),path,target.GetRootLayer(),path)
            target.GetRootLayer().Save()
        report={'passed':True,'scene_scale':cfg['scene_scale'],'metric_calibrated':False,
                'wall_blocked':True,'opening_traversed':True,'ground_contact':True,'hover':True,
                'dynamic_box_before':before.tolist(),'dynamic_box_after':after.tolist(),
                'box_displacement_m':float(np.linalg.norm(after[:2]-before[:2])),
                'proxy_ray_distance_m':float(ray['distance']),'sensor_source':'PhysX collider query; not NuRec RGB depth, not SLAM',
                'pose_writes_during_motion':0,'final':final,'history':history}
        (out/'physics_acceptance.json').write_text(json.dumps(report,indent=2));print('LOCAL_PHYSICS_PASSED',json.dumps({k:v for k,v in report.items() if k not in ('history','final')}),flush=True)
    except BaseException as exc:
        import traceback
        traceback.print_exc();(out/'failure.json').write_text(json.dumps({'error':str(exc)}));raise
    finally:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True);a=p.parse_args();run(a.config,a.output)
