"""Deploy air/ground pairs across all supported components of an existing atlas."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from closed_loop_v8.patrol import paired_spawn_cells,plan_patrol
from closed_loop_v8.full_scene import gaussian_world_sigma
from closed_loop_v8.physical_contract import environment_alignment
from closed_loop_v8.presentation import activity_camera
from tools_v8.audit_crossfly_assets import header
from tools_v8.launch_demo import resolve_scene_index


def clear_air_regions(ply,cfg,regions,altitudes,origin,step):
    count,dtype,offset=header(ply);data=np.memmap(ply,dtype=dtype,mode='r',offset=offset,shape=(count,))
    alignment=environment_alignment(cfg);result={a:mask.copy() for a,mask in regions.items()};counts={a:0 for a in regions}
    bounds={a:(np.argwhere(mask).min(axis=0),np.argwhere(mask).max(axis=0)+1) for a,mask in regions.items()}
    for start in range(0,count,100000):
        chunk=data[start:start+100000];chunk=chunk[chunk['opacity']>np.log(.2/.8)]
        p=alignment.transform(np.column_stack([chunk[k] for k in ('x','y','z')]))
        sig=gaussian_world_sigma(np.column_stack([chunk[f'scale_{i}'] for i in range(3)]),np.column_stack([chunk[f'rot_{i}'] for i in range(4)]),alignment.rotation,alignment.scale)
        radius=3*sig[:,:2]+.2+step*np.sqrt(2)/2
        for actor,mask in result.items():
            lo,hi=bounds[actor];z=altitudes[actor]
            relevant=(p[:,2]-3*sig[:,2]<z+.2)&(p[:,2]+3*sig[:,2]>z-.2)
            relevant &= np.all(p[:,:2]+radius>=origin+lo*step,axis=1)&np.all(p[:,:2]-radius<=origin+hi*step,axis=1)
            for center,r in zip(p[relevant],radius[relevant]):
                low=np.maximum(lo,np.floor((center[:2]-r-origin)/step).astype(int));high=np.minimum(hi,np.ceil((center[:2]+r-origin)/step).astype(int)+1)
                if np.any(high<=low):continue
                counts[actor]+=1;mask[low[0]:high[0],low[1]:high[1]]=False
    return result,counts


def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda:f.read(8*1024*1024),b''):h.update(block)
    return h.hexdigest()


def prepare(index,clearance_ply,output,pairs=5):
    config=resolve_scene_index(index);cfg=json.loads(Path(config).read_text());out=Path(output).resolve();out.mkdir(parents=True,exist_ok=False)
    with np.load(cfg['navigation_map']) as d:data={k:d[k].copy() for k in d.files}
    height=data['height'];top=data['surface_top'];origin=data['origin'];step=float(data['step'])
    cells,tracking=paired_spawn_cells(height,data['safe']&data['body_clear_safe'],data['aerial_safe']&np.isfinite(top),origin,step,pairs)
    ground={f'G{i+1}':[*map(float,origin+c*step),float(height[tuple(c)]+.29)] for i,c in enumerate(cells)}
    routes,lengths,assigned,masks=plan_patrol(ground,height,tracking,tracking,top,origin,step,max_points=3)
    air_regions={'U'+a[1:]:m.copy() for a,m in masks.items()}
    altitudes={a:float(np.max(top[m])+3.) for a,m in air_regions.items()}
    clear,counts=clear_air_regions(clearance_ply,cfg,air_regions,altitudes,origin,step)
    # Remove any blocked air cells from the shared patrol territory, then plan
    # again on the connected region containing the anchor. Unknown space stays out.
    paired_tracking=tracking.copy()
    for actor,region in air_regions.items():paired_tracking[region]&=clear[actor][region]
    routes,lengths,assigned,masks=plan_patrol(ground,height,paired_tracking,paired_tracking,top,origin,step,max_points=3)
    for i,c in enumerate(cells):
        a=f'U{i+1}';g=f'G{i+1}'
        if not clear[a][tuple(c)]:raise ValueError(a+': paired anchor has no Gaussian-cleared air volume')
        if not np.all(clear[a][masks[g]]):raise ValueError(a+': patrol territory intersects Gaussian support')
        masks[a]=masks[g].copy();routes[a]=[p[:2]+[altitudes[a]] for p in routes[g]];lengths[a]=lengths[g]
    starts={**ground,**{'U'+g[1:]:p[:2]+[altitudes['U'+g[1:]]] for g,p in ground.items()}}
    teams=[{'id':f'T{i+1}','ground':f'G{i+1}','aerial':f'U{i+1}','anchor_xy':starts[f'G{i+1}'][:2]} for i in range(pairs)]
    data.update({'patrol_mask_'+a:m for a,m in masks.items()});data['aerial_safe']=np.logical_or.reduce([masks[t['aerial']] for t in teams])
    navpath=out/'navigation_map.npz';np.savez_compressed(navpath,**data)
    xy=np.array([p[:2] for p in ground.values()]);distance=np.linalg.norm(xy[:,None]-xy[None,:],axis=2);np.fill_diagonal(distance,np.inf)
    span=np.ptp(xy,axis=0);oldxy=np.array([p[:2] for a,p in cfg['starts'].items() if a.startswith('G')])
    report={'method':'global farthest-point paired anchors across supported components; no old-start or density-region anchoring',
        'team_count':pairs,'teams':teams,'ground_supported_area_m2':float(data['safe'].sum()*step**2),
        'ground_assigned_area_m2':float(assigned.sum()*step**2),'aerial_cleared_footprint_m2':float(data['aerial_safe'].sum()*step**2),
        'ground_spawn_span_m':span.tolist(),'aerial_spawn_span_m':span.tolist(),'previous_ground_spawn_span_m':np.ptp(oldxy,axis=0).tolist(),
        'minimum_same_kind_xy_separation_m':float(distance.min()),'pair_xy_separation_m':0.,
        'air_altitudes_world_z':altitudes,'air_gaussians_intersecting_territory':counts,
        'waypoints':sum(len(r) for r in routes.values()),'route_lengths_m':lengths,'model_requests':0,
        'limits':['absolute metric scale unverified','paired sectors cover separated supported regions, not every ground cell','shared surfaces remain approximate reconstructed geometry']}
    cfg.update(starts=starts,teams=teams,patrol_routes=routes,sector_routes={},sectors={a:r[0] for a,r in routes.items()},
        navigation_map=str(navpath),patrol_plan=report,verification_owner='G1',enforce_aerial_footprint=True,
        follow_camera_agents=[],mission_seconds=240,wall_time_budget_seconds=1500,
        scene_label=cfg['scene_id']+f' · {pairs}组空地分散巡检',activity_camera_padding=20.)
    cfg.pop('aerial_flight_band',None)
    target=routes['G1'][-1];cell=tuple(np.rint((np.array(target)-origin)/step).astype(int));cfg['object_position']=target+[float(height[cell]+.05)]
    cfg['camera_eye'],cfg['camera_target']=activity_camera(cfg)
    path=out/'scene_config.json';path.write_text(json.dumps(cfg,indent=2));(out/'patrol_plan.json').write_text(json.dumps(report,indent=2))
    artifacts=[path,navpath]+[Path(cfg[k]) for k in ('scene_usd','terrain_npz','obstacle_mesh_npz')]
    result={'scene_id':cfg['scene_id'],'scene_config':str(path),'source_index':str(index),'physical_robot_count':len(starts),
        'source_ply_sha256':cfg.get('source_ply_sha256'),'scale_evidence':cfg.get('scale_evidence',{}),
        'artifact_sha256':{str(p):digest(p) for p in artifacts},'note':'five globally separated air/ground pairs; estimated source scale unchanged'}
    (out/'scene_index.json').write_text(json.dumps(result,indent=2));print(json.dumps(report,indent=2),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--scene-index',required=True);p.add_argument('--clearance-ply',required=True);p.add_argument('--output',required=True);p.add_argument('--pairs',type=int,default=5)
    a=p.parse_args();prepare(a.scene_index,a.clearance_ply,a.output,a.pairs)
