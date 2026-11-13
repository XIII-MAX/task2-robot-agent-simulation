"""Apply one scene-local Sim(3) scale to every static layer, keeping SI robots."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import numpy as np
from scipy import ndimage
from closed_loop_v8.scene_automation import SurfaceMap
from closed_loop_v8.full_scene import fleet_sectors
from closed_loop_v8.scale_references import require_scene_scale
from tools_v8.gaussian_clearance import body_exclusion


def run(config,evidence_path,index_path,output):
    old=json.loads(Path(config).read_text());evidence=json.loads(Path(evidence_path).read_text());index=json.loads(Path(index_path).read_text())
    scale=require_scene_scale(evidence,index['source_ply_sha256']);ratio=scale/old['scene_scale'];out=Path(output).resolve();out.mkdir(parents=True,exist_ok=False)
    cfg=dict(old);cfg.update(scene_scale=scale,scale_evidence=evidence,source_ply_sha256=index['source_ply_sha256'],
                            scene_translation=(np.array(old['scene_translation'])*ratio).tolist(),
                            scale_note='Same-scene passenger-vehicle category prior, not measured metric calibration')
    for key in ('bounds','camera_eye','camera_target'):cfg[key]=(np.array(old[key])*ratio).tolist()
    cfg['floor_z']=old['floor_z']*ratio
    for key in ('scene_cache_key','gaussian_activity_exclusion','sector_routes'):cfg.pop(key,None)
    for key in ('terrain_npz','obstacle_mesh_npz'):
        with np.load(old[key]) as d:mesh={k:d[k].copy() for k in d.files}
        mesh['vertices']=(mesh['vertices'].astype(float)*ratio).astype(np.float32)
        path=out/Path(old[key]).name;np.savez_compressed(path,**mesh);cfg[key]=str(path)
    with np.load(old['navigation_map']) as d:data={k:d[k].copy() for k in d.files}
    for key in ('height','reference','surface_top','origin','step'):data[key]=data[key]*ratio
    data['interpolate_ground']=np.array(True);cfg['navigation_map']=str(out/'navigation_map.npz')
    np.savez_compressed(cfg['navigation_map'],**data)
    cfg['ground_reference_z']=float(np.min(data['height'][data['safe']]))
    cfg['altitude_range']=[1.,max(12.,float(np.max(data['surface_top'][data['aerial_safe']]))-cfg['ground_reference_z']+15)]
    cfg_path=out/'scene_config.json';cfg_path.write_text(json.dumps(cfg,indent=2))
    subprocess.run([sys.executable,'-u','-m','tools_v8.replace_global_ground_gaussians','--ply',index['source_ply'],'--scene',str(cfg_path),
                    '--output',str(out/'visual'),'--index',str(index_path)],check=True)
    cfg=json.loads(cfg_path.read_text());step=float(data['step']);origin=data['origin'];height=data['height']
    blocked,top,clearance=body_exclusion(out/'visual/global_ground_replaced.ply',cfg,height,data['ground_mask'],origin,step)
    blocked |= data.get('gaussian_body_exclusion',np.zeros_like(blocked))
    distance=ndimage.distance_transform_edt(~blocked)*step;cell_radius=step*np.sqrt(2)/2
    data['safe'] &= distance>=.65+cell_radius
    data['body_clear_safe']=distance>=.5+cell_radius;data['gaussian_body_exclusion']=blocked
    data['surface_top']=np.maximum(data['surface_top'],np.where(np.isfinite(top),top,data['surface_top']))
    nav=SurfaceMap(height,data['safe'],origin,step,height,surface_top=data['surface_top'],body_clear_safe=data['body_clear_safe']);nav.interpolate_ground=True
    free=np.argwhere(data['safe']);xy=origin+free*step
    if not len(free):raise ValueError('no supported ground after physical-scale clearance checks')
    fleet={};selected=[]
    for actor,position in old['starts'].items():
        if not actor.startswith('G'):continue
        anchor=np.array(position[:2])*ratio;dist=np.linalg.norm(xy-anchor,axis=1)
        if selected:dist[np.min(np.linalg.norm(xy[:,None,:]-np.array(selected)[None,:,:],axis=2),axis=1)<2]=np.inf
        best=int(np.argmin(dist))
        if not np.isfinite(dist[best]) or dist[best]>10:raise ValueError(f'{actor}: rescaled spawn has no supported neighbourhood within10m')
        p=xy[best].tolist();selected.append(p);fleet[actor]=p+[nav.z(p)+.29]
    for i,actor in enumerate(a for a in old['starts'] if a.startswith('U')):
        p=fleet['G'+actor[1:]][:2];fleet[actor]=p+[max(nav.z(p),nav.z(p,kind='aerial'))+3.+.3*(i%3)]
    sectors,routes,lengths=fleet_sectors(fleet,height,data['safe'],data['surface_top'],origin,step)
    cfg.update(starts=fleet,sectors=sectors,sector_routes=routes,require_gaussian_body_guard=True)
    target=sectors['G'+str(len(selected))][:2];cfg['object_position']=target+[nav.z(target)+.06]
    cfg['scale_change_audit']={'old_scale':old['scene_scale'],'new_scale':scale,'ratio':ratio,
        'static_layers':['Gaussian root transform and covariance support','visible/collision terrain vertices','obstacle vertices','map origin/step/heights','bounds and overview camera'],
        'robot_asset_scale':1.,'ground_spawn_offset_m':.29,'aerial_AGL_base_m':3.,'mesh_reconstructed_again':False,
        'limitation':'Existing approximate static geometry is uniformly rescaled; reconstruction accuracy is not improved by changing scale'}
    cfg_path.write_text(json.dumps(cfg,indent=2));np.savez_compressed(cfg['navigation_map'],**data)
    report=json.loads((Path(config).parent/'coverage_report.json').read_text());report.update(scale_evidence=evidence,starts=fleet,route_lengths_m=lengths,
        grid_step_m=step,ground_components=int(ndimage.label(data['safe'])[1]),gaussian_body_clearance=clearance,scale_change_audit=cfg['scale_change_audit'])
    report['areas']={k:v*ratio**2 for k,v in report['areas'].items()};report['areas']['ground_navigable_m2']=float(data['safe'].sum()*step**2)
    if report.get('seam_refinement'):
        for key in ('maximum_gap_m','maximum_observed_height_error_m'):report['seam_refinement'][key]*=ratio
        report['seam_refinement']['thresholds_scaled_with_existing_geometry']=True
    if report.get('spawn_quality'):
        counts={tuple(t['grid']):t['point_count'] for t in index['tiles']};threshold=report['spawn_quality']['minimum_tile_sample_count']
        tile_keys=np.floor(xy/(index['tile_width_source']*scale)).astype(int)
        report['spawn_quality']['eligible_safe_m2']=float(sum(counts.get(tuple(k),0)>=threshold for k in tile_keys)*step**2)
    (out/'coverage_report.json').write_text(json.dumps(report,indent=2));(out/'planned_routes.json').write_text(json.dumps(routes,indent=2))
    alignment={'source_frame':'ply_original','target_frame':'world','source_ply_sha256':index['source_ply_sha256'],'stage_meters_per_unit':1.,
        'sim3':{'scale':scale,'rotation_matrix_3x3':index['rotation'],'translation_m':cfg['scene_translation']},
        'calibration_method':evidence['method'],'status':'ESTIMATED_NOT_MEASURED','rmse_m':None,'reference_measurements':evidence['objects'],
        'relative_uncertainty':evidence['relative_uncertainty'],'robot_asset_scale':1.,'report_5_percent_metric_target_met':False}
    (out/'alignment.json').write_text(json.dumps(alignment,indent=2))
    print('FULL_SCENE_RESCALED',json.dumps({'ratio':ratio,'new_scale':scale,'robot_scale':1.,'navigation_step_m':step,'route_lengths_m':lengths,'areas':report['areas']}),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--scale-evidence',required=True);p.add_argument('--index',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();run(a.config,a.scale_evidence,a.index,a.output)
