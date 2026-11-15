"""Quality-selected paired starts; complete ground sectors and a global UAV sweep."""
import argparse,json,math
from pathlib import Path
import numpy as np
import cv2
from scipy import ndimage
from closed_loop_v8.coverage import quality_anchors,connected_territories,coverage_route,balanced_air_regions
from closed_loop_v8.scene_automation import SurfaceMap
from closed_loop_v8.presentation import activity_camera
from tools_v8.launch_demo import resolve_scene_index
from tools_v8.prepare_paired_patrol import clear_air_regions,digest


def prepare(index,quality,clearance_ply,output,aerial_focal_mm=15.,aerial_speed=1.2,coverage_margin=1.):
    if not 4<=aerial_focal_mm<=35 or not .3<=aerial_speed<=4 or not .5<=coverage_margin<=1:raise ValueError('invalid survey optics/speed/margin')
    cfg=json.loads(Path(resolve_scene_index(index)).read_text());out=Path(output).resolve();out.mkdir(parents=True,exist_ok=False)
    with np.load(cfg['navigation_map']) as source:d={k:source[k].copy() for k in source.files if not k.startswith(('patrol_mask_','coverage_'))}
    h=d['height'];top=d['surface_top'].copy();origin=d['origin'];step=float(d['step']);safe=d['safe']&d['body_clear_safe']
    clearance=ndimage.distance_transform_edt(np.pad(safe,1))[1:-1,1:-1]*step;tracking=safe&(clearance>=max(.6,1.5*step))
    # The flight envelope is above every reconstructed obstacle, not at ground height.
    ceiling=float(np.nanmax(top));flight_z=ceiling+60.
    envelope=cfg.get('gaussian_activity_exclusion',{})
    gaussian_ceiling=float(envelope['height_envelope_m'][1])+3*float(envelope['maximum_sigma_m'])
    if flight_z<=gaussian_ceiling+.5:raise ValueError('cruise plane is not above the complete retained Gaussian support bound')
    observed=np.argwhere(d['aerial_safe']);hull=cv2.convexHull(observed[:,::-1].astype(np.int32));scan=np.zeros(h.shape,np.uint8);cv2.fillConvexPoly(scan,hull,1)
    scan=ndimage.distance_transform_edt(np.pad(scan.astype(bool),1))[1:-1,1:-1]*step>=2.
    cleared,counts=clear_air_regions(clearance_ply,cfg,{'global':scan},{'global':flight_z},origin,step);air=cleared['global']
    anchors=quality_anchors(json.loads(Path(quality).read_text()),tracking&air,origin,step,5)
    starts={};yaws={}
    for i,row in enumerate(anchors,1):
        cell=tuple(row['cell']);xy=(origin+np.array(cell)*step).tolist();starts[f'G{i}']=xy+[float(h[cell]+.29)];starts[f'U{i}']=xy+[flight_z+2*(i-1)];yaws[f'G{i}']=row['heading_rad']
    ground_masks,ground_assigned=connected_territories(tracking,{a:p for a,p in starts.items() if a.startswith('G')},origin,step)
    air_masks=balanced_air_regions(air,{a:p for a,p in starts.items() if a.startswith('U')},origin,step);air_assigned=np.logical_or.reduce(list(air_masks.values()))
    masks={**ground_masks,**air_masks};routes={};proofs={};lengths={}
    # Inscribed nominal nadir footprint, 30% margin for tilt/sampling; not visibility GT.
    radii=np.maximum(step,(flight_z-top)*(20.955/aerial_focal_mm/(16/9)/2)*.7).astype(np.float32)
    nav_top=np.full(h.shape,ceiling,np.float32)
    for actor,mask in masks.items():
        radius=(1.6 if actor.startswith('G') else radii)*coverage_margin
        route,proof=coverage_route(mask,starts[actor],origin,step,radius)
        if actor.startswith('U'):
            # Launch together in clear regions, then transit through the global
            # validated plane to a balanced sector, with separate altitude lanes.
            c=np.rint((np.array(starts[actor][:2])-origin)/step).astype(int);near=c+np.array([3,0])
            if not air[tuple(near)]:raise ValueError('no short cleared launch leg')
            route=[(origin+near*step).tolist()]+route
        routes[actor]=route if actor.startswith('G') else [p+[starts[actor][2]] for p in route]
        motion_mask=mask if actor.startswith('G') else air
        nav=SurfaceMap(h,motion_mask,origin,step,aerial_safe=motion_mask,surface_top=nav_top);kind='ground' if actor.startswith('G') else 'aerial';current=starts[actor];length=0.
        for target in routes[actor]:
            path=nav.plan(current,target,kind);length+=sum(np.linalg.norm(np.array(b[:2])-a[:2]) for a,b in zip(path,path[1:]));current=target
        proof['coverage_waypoints']=proof['waypoints'];proof['waypoints']=len(route)
        proofs[actor]=proof;lengths[actor]=float(length);print('COVERAGE_SECTOR',actor,len(route),round(length,1),proof,flush=True)
    d.update(aerial_safe=air,surface_top=nav_top,coverage_ground_mask=ground_assigned,coverage_aerial_mask=air_assigned,coverage_aerial_radius=radii,coverage_surface_top=top)
    d.update({'patrol_mask_'+actor:(mask if actor.startswith('G') else air) for actor,mask in masks.items()})
    d.update({'coverage_sector_'+actor:mask for actor,mask in air_masks.items()});navpath=out/'navigation_map.npz';np.savez_compressed(navpath,**d)
    teams=[{'id':f'T{i}','ground':f'G{i}','aerial':f'U{i}','anchor_xy':starts[f'G{i}'][:2]} for i in range(1,6)]
    oldplan=cfg.get('patrol_plan',{});report={'method':'four-view quality-ranked paired starts + connected ground sectors + balanced aerial strips and sweep with footprint-gap filling',
        'quality_anchors':anchors,'quality_source':str(quality),'ground_supported_area_m2':float(d['safe'].sum()*step**2),
        'ground_assigned_area_m2':float(ground_assigned.sum()*step**2),'aerial_cleared_footprint_m2':float(air.sum()*step**2),
        'aerial_assigned_area_m2':float(air_assigned.sum()*step**2),'aerial_scan_envelope_m2':float(scan.sum()*step**2),
        'unassigned_air_cells':int((air&~air_assigned).sum()),'unassigned_ground_safe_cells':int((d['safe']&~ground_assigned).sum()),
        'waypoints':sum(map(len,routes.values())),'coverage_plan':proofs,'route_lengths_m':lengths,'flight_plane_world_z':flight_z,
        'flight_clearance_above_highest_reconstructed_obstacle_m':60.,'gaussians_intersecting_flight_plane':counts['global'],
        'retained_gaussian_three_sigma_upper_bound_world_z':gaussian_ceiling,
        'air_altitudes_world_z':{a:p[2] for a,p in starts.items() if a.startswith('U')},'aerial_altitude_lane_separation_m':2.,
        'aerial_camera_focal_mm':aerial_focal_mm,'planned_footprint_margin':coverage_margin,
        'aerial_nominal_footprint_radius_m_range':[float(radii[air_assigned].min()),float(radii[air_assigned].max())],
        'previous_aerial_cleared_area_m2':oldplan.get('aerial_cleared_footprint_m2'),'model_requests':0,
        'limits':['absolute metric scale unverified','ground cannot cross disconnected/unmodelled floor',
            'air survey envelope is a simulation model above the scan hull, not verified real-world free space',
            'planned footprint coverage is not executed coverage or occlusion-verified RGB observation']}
    duration=max(lengths[a]/(.20 if a.startswith('G') else aerial_speed)+(0 if a.startswith('G') else len(routes[a])*5) for a in starts)*2+300
    cfg.update(starts=starts,robot_start_yaws=yaws,teams=teams,patrol_routes=routes,sectors={a:r[0] for a,r in routes.items()},sector_routes={},
        navigation_map=str(navpath),coverage_grid=str(navpath),coverage_ground_radius=1.6,patrol_plan=report,
        enforce_aerial_footprint=True,aerial_flight_band=[flight_z-.3,flight_z+8.5],altitude_range=[flight_z-cfg['ground_reference_z']-.5,flight_z+8.7-cfg['ground_reference_z']],
        sensor_far_clip=5000.,lidar_max_range={'ground':40.,'aerial':300.},aerial_camera_nadir=True,aerial_camera_focal_mm=aerial_focal_mm,aerial_speed=aerial_speed,global_aerial_survey=True,sensor_rgb_source='original hybrid simulation RGB; generative repair disabled',
        max_agent_rounds=max(64,max(map(len,routes.values()))*3+12),mission_seconds=math.ceil(duration),wall_time_budget_seconds=math.ceil(duration*6),
        follow_camera_agents=[],verification_owner='G1',scene_label='scene_002 · 清晰区域部署与全场空中巡检')
    target=routes['G1'][-1];cell=tuple(np.rint((np.array(target)-origin)/step).astype(int));cfg['object_position']=target+[float(h[cell]+.05)]
    # Default framing starts over the deployment region; full-scene control remains available.
    camera_cfg=dict(cfg,starts={a:p for a,p in starts.items() if a.startswith('G')},sectors={},activity_camera_padding=10.,activity_camera_direction=[0,-.6,.8])
    cfg['camera_eye'],cfg['camera_target']=activity_camera(camera_cfg)
    path=out/'scene_config.json';path.write_text(json.dumps(cfg,indent=2));(out/'patrol_plan.json').write_text(json.dumps(report,indent=2))
    assets=[path,navpath]+[Path(cfg[k]) for k in ('scene_usd','terrain_npz','obstacle_mesh_npz')]
    result={'scene_id':cfg['scene_id'],'scene_config':str(path),'source_index':str(index),'source_ply_sha256':cfg.get('source_ply_sha256'),
        'physical_robot_count':10,'scale_evidence':cfg.get('scale_evidence',{}),'artifact_sha256':{str(p):digest(p) for p in assets},
        'note':'quality-ranked paired XY starts; global aerial survey, ground connected support only'}
    (out/'scene_index.json').write_text(json.dumps(result,indent=2));print('COVERAGE_PREPARATION_COMPLETE',json.dumps(report),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('scene-index','quality','clearance-ply','output'):p.add_argument('--'+name,required=True)
    a=p.parse_args();prepare(a.scene_index,a.quality,a.clearance_ply,a.output)
