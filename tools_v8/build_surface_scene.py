"""Build conservative collision and navigation geometry from held-out stereo pairs."""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
from scipy import ndimage
from scipy.stats import binned_statistic_2d
from closed_loop_v8.alignment import SceneAlignment
from closed_loop_v8.scene_automation import SurfaceMap,estimate_scale,cache_key
from closed_loop_v8.geometry import matrix_quaternion


def fit_road_plane(candidates):
    if len(candidates)<200:raise ValueError('not enough road observations')
    low,high=np.percentile(candidates[:,2],[3,45]);candidates=candidates[(candidates[:,2]>=low)&(candidates[:,2]<=high)]
    rng=np.random.default_rng(41);samples=candidates[rng.choice(len(candidates),min(10000,len(candidates)),replace=False)]
    best=np.zeros(len(samples),bool);plane=None
    for _ in range(600):
        p=samples[rng.choice(len(samples),3,replace=False)];design=np.c_[p[:,:2],np.ones(3)]
        if abs(np.linalg.det(design))<1e-6:continue
        coeff=np.linalg.solve(design,p[:,2])
        if np.linalg.norm(coeff[:2])>.3:continue
        inliers=np.abs(samples[:,2]-(np.c_[samples[:,:2],np.ones(len(samples))]@coeff))<.06
        if inliers.sum()>best.sum():best=inliers;plane=coeff
    if plane is None:raise ValueError('no stable low-slope road surface')
    return np.linalg.lstsq(np.c_[samples[best,:2],np.ones(best.sum())],samples[best,2],rcond=None)[0]


def build(capture,output,alignment_path,shared_mesh=False,require_auto_scale=False):
    root=Path(capture);out=Path(output);out.mkdir(parents=True,exist_ok=False)
    meta=json.loads((root/'capture.json').read_text());report=json.loads((root/'auto_geometry_report.json').read_text())
    alignment=SceneAlignment.load(alignment_path)
    try:
        estimate=estimate_scale(report['independent_cars']);scale=estimate['scale'];scale_source='automatic_semantic_estimate'
    except ValueError as error:
        if require_auto_scale:raise ValueError('automatic scale evidence insufficient; no manual/default multiplier substituted') from error
        estimate={'status':'insufficient_evidence','reason':str(error),'metric_calibrated':False}
        scale=alignment.scale;scale_source='previous_scene_alignment_reused'
    arrays=[np.load(root/f'surface_{i}.npz') for i in (0,1)]
    # Region metadata only chooses the working area, never the metric scale.
    region=np.array(meta['roi_xy'])*scale;region += np.array([-2,2,-2,2])
    step=.10;x=np.arange(region[0],region[1]+step,step);y=np.arange(region[2],region[3]+step,step)
    origin=[float(x[0]+step/2),float(y[0]+step/2)]
    grids=[];colors=[];excluded=[];spreads=[];counts=[]
    for a in arrays:
        valid=a['valid'];points=a['xyz'][valid]*scale;rgb=a['color'][valid];exclude=a['excluded'][valid]
        def grid(values,stat):return binned_statistic_2d(points[:,0],points[:,1],values,statistic=stat,bins=[x,y]).statistic
        grids.append(grid(points[:,2],'median'));counts.append(grid(points[:,2],'count'))
        colors.append(np.stack([grid(rgb[:,i],'median') for i in range(3)],axis=-1))
        excluded.append(grid(exclude.astype(float),'mean'))
        spreads.append(grid(points[:,2],lambda z:np.percentile(z,90)-np.percentile(z,10) if len(z)>1 else np.inf))
    h,reference=grids;xx,yy=np.meshgrid(x[:-1]+step/2,y[:-1]+step/2,indexing='ij')
    observed=np.isfinite(h)&np.isfinite(reference)&(counts[0]>=4)&(counts[1]>=4)
    agreement=observed&(np.abs(h-reference)<.10)&(spreads[0]<.12)&(spreads[1]<.12)
    color=np.nan_to_num(colors[0]);saturation=(color.max(axis=-1)-color.min(axis=-1))/np.maximum(color.max(axis=-1),1)
    neutral=(saturation<.24)&(color.mean(axis=-1)>95)&(excluded[0]<.05)&(excluded[1]<.05)
    masks=[np.isfinite(z)&neutral&(counts[i]>=4)&(spreads[i]<.3) for i,z in enumerate(grids)]
    planes=[fit_road_plane(np.c_[xx[mask],yy[mask],z[mask]]) for z,mask in zip(grids,masks)]
    plane=planes[0]
    expected=plane[0]*xx+plane[1]*yy+plane[2]
    held_out=planes[1][0]*xx+planes[1][1]*yy+planes[1][2]
    # Filtering removes stereo quantization, not holes in coverage.
    present=np.isfinite(h)
    nearest=ndimage.distance_transform_edt(~present,return_distances=False,return_indices=True)
    smooth=ndimage.median_filter(h[tuple(nearest)],size=3)
    gradient=np.hypot(*np.gradient(smooth,step))
    support0=masks[0]&(np.abs(h-expected)<.10)
    support1=masks[1]&(np.abs(reference-held_out)<.10)
    nearby0=ndimage.distance_transform_edt(~support0)*step<=.2
    nearby1=ndimage.distance_transform_edt(~support1)*step<=.2
    obstacle=(np.isfinite(h)&(h-expected>.25))|(np.isfinite(reference)&(reference-held_out>.25))|(~neutral)
    road=nearby0&nearby1&~obstacle
    if not shared_mesh:road &= np.abs(expected-held_out)<.08
    # Fit a supported sloped patch rather than interpreting disparity noise as
    # curbs. Interpolation stays within0.2m of observations from EACH view.
    smooth[road]=(expected[road]+held_out[road])/2 if shared_mesh else expected[road]
    debug={'finite':int(present.sum()),'observed':int(observed.sum()),'agreement':int(agreement.sum()),
           'neutral':int((agreement&neutral).sum()),'near_plane':int((agreement&neutral&(np.abs(smooth-expected)<.20)).sum()),
           'road':int(road.sum()),'max_road_clearance_m':float(ndimage.distance_transform_edt(road).max()*step),
           'plane':plane.tolist()}
    (out/'filter_audit.json').write_text(json.dumps(debug,indent=2))
    np.savez_compressed(out/'filter_debug.npz',height=h,reference=reference,smooth=smooth,agreement=agreement,neutral=neutral,
                        expected=expected,gradient=gradient,road=road,origin=origin,step=step,held_out=held_out)
    print('SURFACE_FILTERS',json.dumps(debug),flush=True)
    safe=ndimage.distance_transform_edt(road)*step>=.55
    labels,n=ndimage.label(safe)
    if not n:raise ValueError('no road corridor supports robot footprint and uncertainty margin')
    sizes=np.bincount(labels.ravel());sizes[0]=0;safe=labels==sizes.argmax()
    if safe.sum()<100:raise ValueError('supported road component is too small')
    safe_xy=np.c_[xx[safe],yy[safe]]
    activity_low=safe_xy.min(axis=0)-.65;activity_high=safe_xy.max(axis=0)+.65
    active=(xx>=activity_low[0])&(xx<=activity_high[0])&(yy>=activity_low[1])&(yy<=activity_high[1])
    if shared_mesh:smooth[active]=(expected[active]+held_out[active])/2
    cells=np.argwhere(safe);first=cells[np.argmax(np.linalg.norm(cells-cells.mean(axis=0),axis=1))]
    last=cells[np.argmax(np.linalg.norm(cells-first,axis=1))]
    visual_reference=smooth.copy() if shared_mesh else held_out
    nav=SurfaceMap(smooth,safe,origin,step,visual_reference)
    def point(cell):return (np.array(origin)+cell*step).tolist()
    a,b=point(first),point(last);path=nav.plan(a,b)
    if sum(np.linalg.norm(np.array(v[:2])-u[:2]) for u,v in zip(path,path[1:]))<3:raise ValueError('supported route shorter than three metres')
    # Keep the second ground actor in a different part of the checked road.
    distance_to_b=np.linalg.norm((cells-last)*step,axis=1)
    alternatives=cells[(distance_to_b>1.4)&(distance_to_b<2.5)]
    if len(alternatives)==0:raise ValueError('no separated second robot position')
    g2cell=alternatives[np.argmax(ndimage.distance_transform_edt(safe)[tuple(alternatives.T)])]
    target_cells=cells[(np.linalg.norm((cells-first)*step,axis=1)>1.5)&(distance_to_b>1.0)]
    target_cell=target_cells[np.argmin(np.linalg.norm((target_cells-g2cell)*step,axis=1))]
    g2=point(g2cell);target=point(target_cell)
    if np.linalg.norm(np.array(target)-g2)<.8:
        target=point(last);b=point(cells[np.argmin(np.linalg.norm(cells-(first+last)/2,axis=1))])
    vertices=np.column_stack([xx.ravel(),yy.ravel(),smooth.ravel()]).astype('float32');faces=[];ny=smooth.shape[1]
    # Render-derived surface includes cars/curbs; do not bridge missing observations.
    for i in range(smooth.shape[0]-1):
        for j in range(smooth.shape[1]-1):
            if np.all(active[i:i+2,j:j+2]) if shared_mesh else np.all(present[i:i+2,j:j+2]):
                p=i*ny+j;q=(i+1)*ny+j;faces.extend([[p,q,p+1],[p+1,q,q+1]])
    # Vertex colors project the recorded top view onto the same actual mesh.
    eye=np.array(meta['views'][0]['eye']);local=vertices/scale-eye;depth=-local[:,2]
    k=np.array(meta['intrinsics']);uv=np.c_[k[0,2]+local[:,0]/depth*k[0,0],k[1,2]-local[:,1]/depth*k[1,1]].astype('float32')
    image=cv2.imread(str(root/meta['views'][0]['image']))
    sampled=cv2.remap(image,uv[:,0].reshape(-1,1),uv[:,1].reshape(-1,1),cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE).reshape(-1,3)[:,::-1]/255.
    np.savez_compressed(out/'collision_terrain.npz',vertices=vertices,faces=np.array(faces,dtype='int32'),colors=sampled.astype('float32'))
    np.savez_compressed(out/'navigation_map.npz',height=smooth,safe=safe,reference=visual_reference,origin=origin,step=step)
    norm=meta['normalized_scene'];floor=float(np.median(smooth[safe]))
    cfg={'scene_usd':norm['scene_usd'],'scene_scale':scale,'scene_translation':(np.array(norm['scene_translation'])*scale).tolist(),
         'scene_orientation':norm['scene_orientation'],'terrain_npz':str((out/'collision_terrain.npz').resolve()),
         'navigation_map':str((out/'navigation_map.npz').resolve()),'require_surface_guard':True,
         'terrain_visible':shared_mesh,'surface_representation':'shared_visible_mesh' if shared_mesh else 'hidden_stereo_proxy',
         'floor_z':float(np.nanmin(h)-10),'hide_ground':True,'ground_reference_z':floor,'altitude_range':[.4,8],
         'starts':{'G1':a+[nav.z(a)+.29],'G2':g2+[nav.z(g2)+.29],
                   'U1':a+[nav.z(a)+2.5],'U2':g2+[nav.z(g2)+3.5]},
         'sectors':{'G1':b,'G2':target,'U1':b+[nav.z(b)+2.5],'U2':target+[nav.z(target)+3.5]},
         'object_position':target+[nav.z(target)+.06],
         'bounds':[float(activity_low[0]),float(activity_high[0]),float(activity_low[1]),float(activity_high[1])],
         'sensor_radius':{'ground':1.6,'aerial':5.},'collision_boxes':[],'dynamic_boxes':[],
         'camera_eye':(np.array([*np.mean([a,b],axis=0),floor])+[-5,-7,7]).tolist(),
         'camera_target':(np.array([*np.mean([a,b],axis=0),floor+.7])).tolist(),'resolution':[1280,960],
         'scale_note':scale_source+'; estimated, not a measured metric calibration',
         'collision_note':'RGB virtual stereo surface with held-out pair checks; unknown regions and obstacle footprints excluded from navigation',
         'scale_evidence':estimate,'max_agent_rounds':8}
    (out/'scene001_demo.json').write_text(json.dumps(cfg,indent=2))
    diagnostic={'scale':scale,'scale_source':scale_source,'scale_evidence':estimate,'road_plane_world':plane.tolist(),
                'observed_cells':int(observed.sum()),'independently_consistent_cells':int(agreement.sum()),
                'safe_cells':int(safe.sum()),'step_m':step,'footprint_and_uncertainty_margin_m':.55,
                'held_out_reconstruction_difference_p95_m':float(np.percentile(np.abs(smooth[safe]-held_out[safe]),95)),
                'surface_representation':cfg['surface_representation'],
                'held_out_road_plane_world':planes[1].tolist(),'maximum_model_support_distance_each_view_m':.2,
                'starts':cfg['starts'],'sectors':cfg['sectors']}
    (out/'surface_audit.json').write_text(json.dumps(diagnostic,indent=2))
    image=np.zeros((*safe.shape,3),dtype='uint8');image[present]=(60,60,60);image[road]=(130,130,130);image[safe]=(40,190,70)
    cv2.imwrite(str(out/'traversability.png'),cv2.rotate(image,cv2.ROTATE_90_COUNTERCLOCKWISE))
    print('SURFACE_SCENE',json.dumps(diagnostic),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--capture',required=True);p.add_argument('--output',required=True);p.add_argument('--alignment',default='config/scene_alignment.json');p.add_argument('--shared-mesh',action='store_true');p.add_argument('--require-auto-scale',action='store_true')
    a=p.parse_args();build(a.capture,a.output,a.alignment,a.shared_mesh,a.require_auto_scale)
