"""Actual source-mesh contacts with collider-disabled negative controls."""
import argparse,json,traceback
from pathlib import Path
import numpy as np
import trimesh
from closed_loop_v8.geometry import camera_quaternion
from closed_loop_v8.physical_contract import static_points,metric_status


def plan_probes(cfg):
    with np.load(cfg['terrain_npz']) as data:
        floor=trimesh.Trimesh(static_points(data['vertices'],cfg,'terrain'),data['faces'],process=False)
    with np.load(cfg['obstacle_mesh_npz']) as data:
        wall=trimesh.Trimesh(static_points(data['vertices'],cfg,'obstacles'),data['faces'],process=False)
    with np.load(cfg['navigation_map']) as nav:
        cells=np.argwhere(nav['safe']);xy=nav['origin']+cells*float(nav['step'])
    actors=np.array(list(cfg['starts'].values()))
    distance=np.min(np.linalg.norm(xy[:,None,:]-actors[None,:,:2],axis=2),axis=1)
    target=np.mean(actors[:,:2],axis=0)
    order=np.argsort(np.linalg.norm(xy-target,axis=1)+np.where(distance<1.5,1e6,0))
    for i in order[:100]:
        p=xy[i];hits,_,_=floor.ray.intersects_location([[*p,100]],[[0,0,-1]],multiple_hits=False)
        if len(hits):drop=hits[0]+[0,0,.8];ground=float(hits[0,2]);break
    else:raise ValueError('no safe real ground patch for falling cube')
    centers=wall.triangles_center;normals=wall.face_normals
    eligible=(np.abs(normals[:,2])<.15)&(wall.area_faces>.2)&(centers[:,2]>cfg['ground_reference_z']+.2)&(centers[:,2]<cfg['ground_reference_z']+3.)
    indices=np.where(eligible)[0];indices=indices[np.argsort(np.linalg.norm(centers[indices]-np.r_[target,1.],axis=1))]
    for i in indices:
        c=centers[i];triangle=wall.triangles[i];edges=np.roll(triangle,-1,axis=0)-triangle
        edge_dist=np.linalg.norm(np.cross(c-triangle,edges),axis=1)/np.linalg.norm(edges,axis=1)
        if edge_dist.min()<.13:continue
        for sign in (1,-1):
            n=normals[i]*sign;start=c+n*.7
            hits,_,_=wall.ray.intersects_location([start],[-n],multiple_hits=False)
            if len(hits) and np.linalg.norm(hits[0]-c)<.02:
                tangent=np.cross(n,[0,0,1]);tangent/=np.linalg.norm(tangent)
                targets=np.array([c+n*d for d in (.1,.4,.7)])
                camera=None
                for distance in (.95,1.2,.85,1.5):
                    for z in (.12,.25,.4,0.):
                        for sideways in (0.,.3,-.3):
                            eye=c+n*distance+tangent*sideways+[0,0,z]
                            rays=targets-eye;lengths=np.linalg.norm(rays,axis=1)
                            loc,ray,_=wall.ray.intersects_location(np.repeat([eye],3,axis=0),rays/lengths[:,None],multiple_hits=False)
                            if len(loc) and np.any(np.linalg.norm(loc-eye,axis=1)<lengths[ray]-.04):continue
                            camera=eye;break
                        if camera is not None:break
                    if camera is not None:break
                if camera is None:continue
                return {'fall_start':drop.tolist(),'ground_z':ground,'wall_point':c.tolist(),'wall_normal':n.tolist(),
                    'wall_start':start.tolist(),'wall_triangle_index':int(i),'wall_source_triangle':triangle.tolist(),
                    'wall_camera_eye':camera.tolist(),'wall_camera_target':(c+n*.35).tolist()}
    raise ValueError('no isolated source wall triangle for collision probe')


def run(config,output):
    cfg=json.loads(Path(config).read_text());out=Path(output);out.mkdir(parents=True,exist_ok=False)
    probes=plan_probes(cfg);(out/'probes.json').write_text(json.dumps(probes,indent=2))
    cfg=dict(cfg,dynamic_boxes=[{'id':'FallProbe','center':probes['fall_start'],'size':[.2,.2,.2],'mass':1.,'contact_report':True},
                              {'id':'WallProbe','center':probes['wall_start'],'size':[.16,.16,.16],'mass':1.,'contact_report':True,'disable_gravity':True}])
    from tools_v8.capture_quality_audit import AuditAdapter
    adapter=None
    try:
        adapter=AuditAdapter(cfg,out)
        from pxr import UsdGeom,UsdPhysics,PhysxSchema,PhysicsSchemaTools,Gf
        from omni.physx import get_physx_simulation_interface
        import imageio.v2 as imageio
        import omni.usd
        contacts=[]
        def on_contact(headers,data):
            for h in headers:
                paths=[str(PhysicsSchemaTools.intToSdfPath(x)) for x in (h.collider0,h.collider1)]
                if any('/World/Dynamic/' in p for p in paths):contacts.append({'paths':paths,'contacts':int(h.num_contact_data)})
        subscription=get_physx_simulation_interface().subscribe_contact_report_events(on_contact)
        n=np.array(probes['wall_normal']);wall_point=np.array(probes['wall_point']);histories={}
        def reset():
            for name,key in (('FallProbe','fall_start'),('WallProbe','wall_start')):
                body=adapter.dynamic_objects[name]
                body.set_world_poses(positions=np.array([probes[key]]),orientations=np.array([[1.,0,0,0]]))
                body.set_linear_velocities(np.array([-n*.5 if name=='WallProbe' else np.zeros(3)]))
                body.set_angular_velocities(np.zeros((1,3)))
        # Camera positions derived from the actual test locations.
        camera_views={'T01':(np.array(probes['fall_start'])+[1.4,1.4,.7],np.array(probes['fall_start'])+[0,0,-.35]),
                      'T02':(np.array(probes['wall_camera_eye']),np.array(probes['wall_camera_target']))}
        for name in ('T01','T02','negative_control'):
            if name=='T02':
                # Interior source Gaussians can cover the camera. Show the
                # actual colliders for this video, rather than a grey splat.
                UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/Reconstruction')).MakeInvisible()
                UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/Collision/SceneObstacles')).MakeVisible()
            if name=='negative_control':
                for path in ('Terrain','SceneObstacles'):
                    UsdPhysics.CollisionAPI(adapter.stage.GetPrimAtPath('/World/Collision/'+path)).GetCollisionEnabledAttr().Set(False)
            reset();contacts.clear();history=[];writer=None
            if name!='negative_control':
                eye,target=camera_views[name]
                adapter.camera.set_world_pose(position=eye,orientation=camera_quaternion(eye,target),camera_axes='usd')
                for _ in range(6):adapter.world.render()
                writer=imageio.get_writer(str(out/(name+'.mp4')),fps=15,codec='libx264',quality=8,macro_block_size=1)
            try:
                for frame in range(90):
                    for _ in range(4):adapter._control();adapter.world.step(render=False)
                    positions={key:np.asarray(body.get_world_poses()[0][0]).tolist() for key,body in adapter.dynamic_objects.items()}
                    history.append(positions)
                    if writer is not None and frame%2==0:
                        adapter.world.render();writer.append_data(adapter.rgb())
                if name!='negative_control':adapter.capture(out/(name+'_final.png'))
            finally:
                if writer is not None:writer.close()
            histories[name]={'positions':history,'contacts':contacts.copy()}
        # Restore every collider before exporting the integrated stage.
        for path in ('Terrain','SceneObstacles'):
            UsdPhysics.CollisionAPI(adapter.stage.GetPrimAtPath('/World/Collision/'+path)).GetCollisionEnabledAttr().Set(True)
        UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/Reconstruction')).MakeVisible()
        UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/Collision/SceneObstacles')).MakeInvisible()
        reset()
        fall=histories['T01']['positions'][-1]['FallProbe'];negative=histories['negative_control']['positions'][-1]
        fall_contact=any('/World/Collision/Terrain' in e['paths'] and '/World/Dynamic/FallProbe' in e['paths'] and e['contacts']>0 for e in histories['T01']['contacts'])
        wall_contact=any('/World/Collision/SceneObstacles' in e['paths'] and '/World/Dynamic/WallProbe' in e['paths'] and e['contacts']>0 for e in histories['T02']['contacts'])
        wall_distances=[float((np.array(h['WallProbe'])-wall_point)@n) for h in histories['T02']['positions']]
        negative_wall=float((np.array(negative['WallProbe'])-wall_point)@n)
        result={'T01':{'status':'PASS' if abs(fall[2]-probes['ground_z']-.1)<.04 and fall_contact else 'FAIL',
            'final_center_z':fall[2],'surface_z':probes['ground_z'],'contact_with_original_terrain':fall_contact,
            'collider_disabled_center_z':negative['FallProbe'][2]},
            'T02':{'status':'PASS' if wall_contact and min(wall_distances)>.04 and negative_wall<-.15 else 'FAIL',
            'minimum_center_distance_to_wall':min(wall_distances),'contact_with_original_obstacle_mesh':wall_contact,
            'collider_disabled_signed_distance':negative_wall},
            'negative_control_passed':negative['FallProbe'][2]<probes['ground_z']-.5 and negative_wall<-.15,
            'T03':{'status':'BLOCKED','reason':'no independently measured real doorway dimensions'},
            'T04':{'status':'BLOCKED','reason':'no measured reference lengths or metric trajectories'},
            'T05':{'status':'PASS' if adapter.import_audit['import_invariants_passed'] else 'FAIL',
                   'scope':'composed SI robot geometry and critical links match original standard USD; not a real environment scale certificate'},
            'metric_scale_status':metric_status(cfg),'model_requests':0}
        (out/'contact_history.json').write_text(json.dumps(histories,indent=2))
        (out/'physics_acceptance.json').write_text(json.dumps(result,indent=2))
        if result['T01']['status']!='PASS' or result['T02']['status']!='PASS' or not result['negative_control_passed']:raise AssertionError('source mesh physics probe failed')
        # An actual composed scene is supplied for inspection, without API keys.
        adapter.stage.GetRootLayer().Export(str(out/'simulation.usda'))
        UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/Reconstruction')).MakeInvisible()
        UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/Collision/SceneObstacles')).MakeVisible()
        eye,target=camera_views['T02'];adapter.camera.set_world_pose(position=eye,orientation=camera_quaternion(eye,target),camera_axes='usd')
        for _ in range(8):adapter.world.render()
        adapter.capture(out/'collider_geometry.png')
        print('PHYSICS_ACCEPTED',json.dumps(result),flush=True)
    except BaseException as exc:
        traceback.print_exc();(out/'failure.json').write_text(json.dumps({'type':type(exc).__name__,'error':str(exc)}));raise
    finally:
        if adapter is not None:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();run(a.config,a.output)
