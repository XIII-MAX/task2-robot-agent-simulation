"""Spread ground robots over supported terrain and UAVs over the scan footprint."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from scipy import ndimage
from scipy.spatial import ConvexHull
import cv2
from closed_loop_v8.mesh_support import rasterize_ground
from closed_loop_v8.physical_contract import static_points,environment_alignment
from closed_loop_v8.patrol import spread_cells,plan_patrol
from closed_loop_v8.full_scene import gaussian_world_sigma
from closed_loop_v8.presentation import activity_camera
from tools_v8.audit_crossfly_assets import header


def prepare(config,background,output):
    cfg=json.loads(Path(config).read_text());out=Path(output).resolve();out.mkdir(parents=True,exist_ok=False)
    with np.load(cfg['navigation_map']) as data:d={k:data[k].copy() for k in data.files}
    origin=d['origin'];step=float(d['step']);shape=d['safe'].shape
    with np.load(cfg['terrain_npz']) as mesh:
        vertices=static_points(mesh['vertices'],cfg,'terrain');faces=mesh['faces']
        h=rasterize_ground(vertices,faces,origin,step,shape)
    observed=np.isfinite(h);height=d['height'];slope=np.hypot(*np.gradient(height,step));obstacles=np.zeros(shape,np.uint8)
    with np.load(cfg['obstacle_mesh_npz']) as mesh:
        points=static_points(mesh['vertices'],cfg,'obstacles');triangles=points[mesh['faces']]
    floor=cfg['ground_reference_z']
    for t in triangles[(triangles[:,:,2].min(axis=1)<floor+1.15)&(triangles[:,:,2].max(axis=1)>floor+.10)]:
        cv2.fillConvexPoly(obstacles,np.rint((t[:,:2]-origin)/step).astype(np.int32)[:,::-1],1)
    ground=ndimage.distance_transform_edt(observed&(slope<.25)&~obstacles.astype(bool))*step>=.6
    ground &= d['body_clear_safe']
    air=np.zeros(shape,np.uint8);hull=ConvexHull(points[:,:2]);polygon=np.rint((points[hull.vertices,:2]-origin)/step).astype(np.int32)[:,::-1]
    cv2.fillConvexPoly(air,polygon,1);air=ndimage.distance_transform_edt(air.astype(bool))*step>=.6
    mesh_top=float(points[:,2].max());flight_z=mesh_top+2.;excluded=np.zeros(shape,bool)
    count,dtype,offset=header(background);data=np.memmap(background,dtype=dtype,mode='r',offset=offset,shape=(count,));alignment=environment_alignment(cfg);relevant_count=0
    for start in range(0,count,150000):
        chunk=data[start:start+150000];chunk=chunk[chunk['opacity']>np.log(.2/.8)]
        p=alignment.transform(np.column_stack([chunk[k] for k in ('x','y','z')]))
        sigma=gaussian_world_sigma(np.column_stack([chunk[f'scale_{i}'] for i in range(3)]),np.column_stack([chunk[f'rot_{i}'] for i in range(4)]),alignment.rotation,alignment.scale)
        relevant=(p[:,2]-3*sigma[:,2]<flight_z+.7)&(p[:,2]+3*sigma[:,2]>flight_z-.4)
        for center,sig in zip(p[relevant],sigma[relevant]):
            relevant_count+=1;radius=3*sig[:2]+.3
            low=np.maximum(0,np.floor((center[:2]-radius-origin)/step).astype(int));high=np.minimum(shape,np.ceil((center[:2]+radius-origin)/step).astype(int)+1)
            if np.any(high<=low):continue
            # AABB covers rotated/correlated Gaussian support conservatively.
            excluded[low[0]:high[0],low[1]:high[1]]=True
    air &= ~excluded
    air_plan=ndimage.distance_transform_edt(air)*step>=1.
    ground_plan=ndimage.distance_transform_edt(ground)*step>=.3
    ground_cells=spread_cells(ground_plan,origin,step,5);air_cells=spread_cells(air_plan,origin,step,5,minimum_distance=5.)
    starts={}
    for i,c in enumerate(ground_cells):starts['G'+str(i+1)]=[*map(float,origin+c*step),float(height[tuple(c)]+.29)]
    for i,c in enumerate(air_cells):starts['U'+str(i+1)]=[*map(float,origin+c*step),flight_z+.2*(i%2)]
    top=np.full(shape,mesh_top,np.float32)
    routes,lengths,assigned,masks=plan_patrol(starts,height,ground_plan,air_plan,top,origin,step,max_points=3)
    d.update(safe=ground,aerial_safe=air,surface_top=top)
    d.update({'patrol_mask_'+actor:mask for actor,mask in masks.items()})
    np.savez_compressed(out/'navigation_map.npz',**d)
    cfg.update(starts=starts,patrol_routes=routes,sectors={a:r[0] for a,r in routes.items()},sector_routes={},navigation_map=str(out/'navigation_map.npz'),
        altitude_range=[flight_z-floor-.2,flight_z-floor+.5],aerial_flight_band=[flight_z-.2,flight_z+.5],
        enforce_aerial_footprint=True,
        follow_camera_agents=[],wall_time_budget_seconds=1500,mission_seconds=240,
        patrol_scope='ground: verified support components; aerial: collider/Gaussian-cleared plane over the scan footprint')
    # A target on a ground robot's own connected route avoids assigning an
    # unreachable target in another disconnected floor component.
    target=routes['G1'][-1][:2];cell=tuple(np.rint((np.array(target)-origin)/step).astype(int));cfg['object_position']=target+[float(height[cell]+.05)]
    cfg['activity_camera_direction']=[0,-.6,.8];cfg['activity_camera_padding']=3.
    cfg['camera_eye'],cfg['camera_target']=activity_camera(cfg)
    ground_xy=np.array([p[:2] for a,p in starts.items() if a.startswith('G')]);air_xy=np.array([p[:2] for a,p in starts.items() if a.startswith('U')])
    report={'ground_supported_area_m2':float(ground.sum()*step**2),'ground_assigned_area_m2':float(assigned.sum()*step**2),
        'aerial_cleared_footprint_m2':float(air.sum()*step**2),'ground_spawn_span_m':np.ptp(ground_xy,axis=0).tolist(),
        'aerial_spawn_span_m':np.ptp(air_xy,axis=0).tolist(),'flight_plane_world_z':flight_z,'original_mesh_highest_z':mesh_top,
        'gaussians_intersecting_flight_band':relevant_count,'ground_regions':int(ndimage.label(ground)[1]),
        'route_lengths_m':lengths,'waypoints':sum(len(r) for r in routes.values()),'model_requests':0,
        'limits':['absolute metric scale unverified','aerial footprint does not imply ground traversability','three-sigma Gaussian support threshold opacity0.2 is an explicit conservative proxy, not measured occupancy']}
    cfg['patrol_plan']=report
    cfg['verification_owner']='G1'
    path=out/'scene_config.json';path.write_text(json.dumps(cfg,indent=2));(out/'patrol_plan.json').write_text(json.dumps(report,indent=2))
    index={'scene_id':cfg['scene_id'],'scene_config':str(path),'physical_robot_count':10,'source_ply_sha256':cfg.get('source_ply_sha256'),
        'scale_evidence':cfg.get('scale_evidence',{}),'note':'distributed geometry-backed patrol; unverified real metric scale'}
    original_index=json.loads((Path(config).parent/'scene_index.json').read_text())
    known_hashes=original_index.get('artifact_sha256',{})
    assets=[path,out/'navigation_map.npz']+[Path(cfg[k]) for k in ('scene_usd','terrain_npz','obstacle_mesh_npz','terrain_texture')]
    index['artifact_sha256']={str(p):known_hashes.get(str(p)) or hashlib.sha256(p.read_bytes()).hexdigest() for p in assets}
    (out/'scene_index.json').write_text(json.dumps(index,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--background-ply',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();prepare(a.config,a.background_ply,a.output)
