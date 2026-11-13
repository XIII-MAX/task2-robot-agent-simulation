"""Repair only small, observed atlas seams; preserve all disconnected regions."""
import argparse
import json
from pathlib import Path
import shutil
import cv2
import numpy as np
from scipy import ndimage
from closed_loop_v8.full_scene import choose_fleet,fleet_sectors
from closed_loop_v8.scene_automation import SurfaceMap


def run(source,output,count=10,index_path=None,clearance_ply=None):
    src=Path(source);out=Path(output).resolve();out.mkdir(parents=True,exist_ok=False)
    cfg=json.loads((src/'scene_config.json').read_text());report=json.loads((src/'coverage_report.json').read_text())
    with np.load(src/'navigation_map.npz') as d:data={k:d[k].copy() for k in d.files}
    h=data['height'];ground=data['ground_mask'];observed=data['aerial_safe'];obstacle=data['obstacle'];step=float(data['step']);origin=data['origin']
    distance,nearest=ndimage.distance_transform_edt(~ground,return_indices=True)
    near_h=h[tuple(nearest)]
    # These cells have two-view surface observations, small holes and a similar
    # elevation. Unseen areas and obstacle columns are never filled.
    fill=(~ground)&observed&(~ndimage.binary_dilation(obstacle,iterations=1))&(distance*step<=.4)&(np.abs(data['surface_top']-near_h)<.35)
    merged=ground|fill;h[fill]=near_h[fill]
    slope=np.hypot(*np.gradient(h,step));body_blocked=np.zeros_like(merged);body_report=None
    if clearance_ply:
        from tools_v8.gaussian_clearance import body_exclusion
        body_blocked,body_top,body_report=body_exclusion(clearance_ply,cfg,h,merged,origin,step)
        data['surface_top']=np.maximum(data['surface_top'],np.where(np.isfinite(body_top),body_top,data['surface_top']))
    safe=ndimage.distance_transform_edt(merged&(slope<.2)&~body_blocked)*step>=.65
    body_clear_safe=ndimage.distance_transform_edt(~body_blocked)*step>=.5
    data.update(height=h,safe=safe,reference=h.copy(),ground_mask=merged,modelled_seam=fill,gaussian_body_exclusion=body_blocked,body_clear_safe=body_clear_safe)
    data['surface_top']=np.maximum(data['surface_top'],h)
    np.savez_compressed(out/'navigation_map.npz',**data)
    old=np.load(src/'ground_mesh.npz');colors=np.zeros((*h.shape,3),np.float32)
    cells=np.rint((old['vertices'][:,:2]-origin)/step).astype(int);colors[tuple(cells.T)]=old['colors']
    colors[fill]=colors[tuple(nearest[:,fill])]
    ii,jj=np.indices(h.shape);xy=np.stack([origin[0]+ii*step,origin[1]+jj*step],axis=-1)
    ids=np.full(h.shape,-1,np.int32);ids[merged]=np.arange(merged.sum())
    quad=merged[:-1,:-1]&merged[1:,:-1]&merged[:-1,1:]&merged[1:,1:];i,j=np.where(quad)
    faces=np.r_[np.c_[ids[i,j],ids[i+1,j],ids[i,j+1]],np.c_[ids[i,j+1],ids[i+1,j],ids[i+1,j+1]]].astype(np.int32)
    np.savez_compressed(out/'ground_mesh.npz',vertices=np.c_[xy[merged],h[merged]].astype(np.float32),faces=faces,colors=colors[merged])
    shutil.copyfile(src/'obstacle_mesh.npz',out/'obstacle_mesh.npz')
    spawn_mask=None;spawn_quality=None
    if index_path:
        index=json.loads(Path(index_path).read_text());width=index['tile_width_source']*cfg['scene_scale']
        threshold=max(300.,float(np.percentile([t['point_count'] for t in index['tiles']],70)))
        gx=np.floor(xy[:,:,0]/width).astype(int);gy=np.floor(xy[:,:,1]/width).astype(int);spawn_mask=np.zeros(h.shape,bool)
        for tile in index['tiles']:
            if tile['point_count']>=threshold:spawn_mask |= (gx==tile['grid'][0])&(gy==tile['grid'][1])
        spawn_quality={'method':'qualified source-sample tile density, upper30percent of indexed tiles',
                       'minimum_tile_sample_count':threshold,'eligible_safe_m2':float((safe&spawn_mask).sum()*step**2),
                       'note':'Spawn quality restriction only; every indexed tile remains in the global map'}
    fleet=choose_fleet(h,safe,origin,step,count,spawn_mask=spawn_mask);nav=SurfaceMap(h,safe,origin,step,h)
    sectors,paths,lengths=fleet_sectors(fleet,h,safe,data['surface_top'],origin,step)
    cfg.update(starts=fleet,sectors=sectors,terrain_npz=str(out/'ground_mesh.npz'),obstacle_mesh_npz=str(out/'obstacle_mesh.npz'),navigation_map=str(out/'navigation_map.npz'))
    cfg['require_gaussian_body_guard']=bool(clearance_ply)
    cfg['sector_routes']=paths
    b=cfg['bounds'];cfg['camera_eye'][2]=cfg['camera_target'][2]+max((b[1]-b[0])*.95,(b[3]-b[2])*1.65)
    target=sectors[f'G{(count+1)//2}'][:2];cfg['object_position']=target+[nav.z(target)+.06]
    (out/'scene_config.json').write_text(json.dumps(cfg,indent=2));(out/'planned_routes.json').write_text(json.dumps(paths,indent=2))
    report.update(fleet_count=len(fleet),starts=fleet,route_lengths_m=lengths,ground_components=int(ndimage.label(safe)[1]),
                  seam_refinement={'source_atlas':str(src),'maximum_gap_m':.4,'maximum_observed_height_error_m':.35,'modelled_cells':int(fill.sum()),'unknown_filled_cells':0})
    report['spawn_quality']=spawn_quality
    report['gaussian_body_clearance']=body_report
    report.update(attempted_tiles=len(report['tiles']),processed_tiles=sum(r['status']=='processed' for r in report['tiles']),rejected_tiles=sum(r['status']!='processed' for r in report['tiles']))
    report['areas'].update(shared_ground_m2=float(merged.sum()*step**2),ground_navigable_m2=float(safe.sum()*step**2))
    (out/'coverage_report.json').write_text(json.dumps(report,indent=2))
    image=np.zeros((*h.shape,3),np.uint8);image[observed]=(65,65,65);image[obstacle]=(60,80,190);image[merged]=(130,145,140);image[safe]=(50,200,60)
    cv2.imwrite(str(out/'coverage_map.png'),cv2.rotate(image,cv2.ROTATE_90_COUNTERCLOCKWISE))
    print('REFINED_FULL_SCENE',json.dumps({'areas':report['areas'],'route_lengths_m':lengths,'seams':report['seam_refinement']}),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--source',required=True);p.add_argument('--output',required=True);p.add_argument('--robots',type=int,default=10);p.add_argument('--index');p.add_argument('--gaussian-clearance-ply')
    a=p.parse_args();run(a.source,a.output,a.robots,a.index,a.gaussian_clearance_ply)
