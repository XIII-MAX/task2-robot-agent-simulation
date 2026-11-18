"""Build an explicitly inferred, textured shared visual/collision road network.

Does not promote the scene or claim measured/fully reconstructed geometry.
"""
import argparse,copy,json,hashlib
from pathlib import Path
import numpy as np
import cv2
from scipy import ndimage
from scipy.spatial import cKDTree
from closed_loop_v8.factory_roads import corridor_grid,road_profile,bounded_road_heights


def build(config,corridors,points,capture,output,step=.4):
 cfg=json.loads(Path(config).read_text());source=json.loads(Path(corridors).read_text());lines=source['corridors'];out=Path(output).resolve();out.mkdir(parents=True,exist_ok=False)
 data=np.load(points);obs=data['xyz'];rgb=data['rgb'];sat=np.ptp(rgb,axis=1)/np.maximum(rgb.max(axis=1),.01)
 # Do not impose the park's ground elevation on the northern hillside road.
 # Height selection is local; the source frame contains real relative relief.
 obs=obs[(obs[:,2]>-12)&(obs[:,2]<80)&(sat<.35)&(rgb.mean(axis=1)>.25)]
 origin,step,ground,dist=corridor_grid(lines,step);ii,jj=np.indices(ground.shape);xy=origin+np.stack([ii,jj],axis=-1)*step
 # Textureless road pixels are represented by few broad Gaussians. Centers
 # alone are not surface coverage. Include the existing two virtual RGB
 # stereo views as low-confidence height observations in the visible corridor.
 stereo=[];height_source_tiles=[]
 for folder in sorted(Path(capture).iterdir()):
  for pair in (0,1):
   path=folder/f'surface_{pair}.npz'
   if not path.exists():continue
   with np.load(path) as d:
    valid=d['valid'][::4,::4];q=d['xyz'][::4,::4][valid]*cfg['scene_scale'];color=d['color'][::4,::4][valid]/255.
   cells=np.rint((q[:,:2]-origin)/step).astype(int);inside=np.all((cells>=0)&(cells<ground.shape),axis=1)&np.isfinite(q).all(axis=1)
   selected=np.flatnonzero(inside);selected=selected[ground[tuple(cells[selected].T)]]
   selected=selected[(q[selected,2]>-12)&(q[selected,2]<50)&(np.ptp(color[selected],axis=1)/np.maximum(color[selected].max(axis=1),.01)<.35)]
   if len(selected):stereo.append(q[selected]);height_source_tiles.append({'tile':folder.name,'pair':pair,'observations':len(selected)})
 if stereo:obs=np.r_[obs,np.concatenate(stereo)]
 height_sum=np.zeros(ground.shape);weight=np.zeros(ground.shape);audits=[]
 for line in lines:
  samples=[]
  for a,b in zip(line['points'],line['points'][1:]):
   samples.extend(np.linspace(a,b,max(2,int(np.ceil(np.linalg.norm(np.array(b)-a)/4.))+1))[:-1])
  # Two anchor neighborhoods must overlap (2 * 9 units). Longer missing
  # intervals are rejected rather than extended across an unseen region.
  samples=np.r_[np.array(samples),[line['points'][-1]]];h,audit=road_profile(samples,obs,radius=9.,max_inferred_gap=18.,allow_nonplanar_proxy=True)
  raw=h.copy();h=ndimage.median_filter(h,size=5);h=ndimage.gaussian_filter1d(h,1.5)
  # The proxy has a bounded slope; it is not an assertion that the noisy PLY
  # is precisely this smooth. Keep the adjustment as an explicit audit field.
  for _ in range(3):
   for order in [range(1,len(h)),range(len(h)-2,-1,-1)]:
    for k in order:
     other=k-1 if isinstance(order,range) and order.step>0 else k+1
     bound=.08*np.linalg.norm(samples[k]-samples[other]);h[k]=np.clip(h[k],h[other]-bound,h[other]+bound)
  d,ix=cKDTree(samples).query(xy.reshape(-1,2),k=3,workers=4);w=1/np.maximum(d,.2)**2;local_h=(np.sum(h[ix]*w,axis=1)/w.sum(axis=1)).reshape(ground.shape)
  influence=np.exp(-.5*(d[:,0].reshape(ground.shape)/(line['width']/2))**2);influence[d[:,0].reshape(ground.shape)>line['width']/2+2]=0
  height_sum+=local_h*influence;weight+=influence;audits.append({'id':line['id'],'height_audit':audit,'maximum_smoothing_adjustment':float(max(abs(h-raw)))})
 height=height_sum/np.maximum(weight,1e-9);raw_height=height.copy();height=bounded_road_heights(height,ground,step)
 grade_adjustment=float(np.max(abs(height[ground]-raw_height[ground])))
 indices=ndimage.distance_transform_edt(~ground,return_distances=False,return_indices=True);height[~ground]=height[tuple(indices[:,~ground])]
 slope=np.hypot(*np.gradient(height,step));safe=ndimage.distance_transform_edt(ground&(slope<.15))*step>=.8
 # Bake original native tile RGB onto the new road surface. Every texel is a
 # projected source view; no generated or sharpened imagery is substituted.
 texture=np.full((*ground.shape,3),160.,np.float32);best=np.full(ground.shape,np.inf);root=Path(capture);used=[]
 for folder in sorted(root.iterdir()):
  if not (folder/'capture.json').exists():continue
  meta=json.loads((folder/'capture.json').read_text());view=meta['views'][0];eye=np.array(view['eye'])*cfg['scene_scale'];k=np.array(meta['intrinsics']);rot=np.array(view['rotation'])
  delta=np.concatenate([xy,height[:,:,None]],axis=-1)-eye;local=delta@rot;depth=-local[:,:,2];u=local[:,:,0]*k[0,0]/np.maximum(depth,.01)+k[0,2];v=-local[:,:,1]*k[1,1]/np.maximum(depth,.01)+k[1,2]
  image=cv2.imread(str(folder/view['image']));score=np.linalg.norm(xy-eye[:2],axis=-1)
  good=ground&(depth>0)&(u>=2)&(u<image.shape[1]-2)&(v>=2)&(v<image.shape[0]-2)&(score<best)
  if good.any():
   sampled=cv2.remap(image,u.astype('float32'),v.astype('float32'),cv2.INTER_LINEAR);texture[good]=sampled[good];best[good]=score[good];used.append(folder.name)
 if np.any(ground&~np.isfinite(best)):raise ValueError('road texture has unobserved cells')
 # UV u is world X, v is world Y. PNG row zero is the largest world Y.
 atlas=np.flip(np.swapaxes(texture,0,1),axis=0).astype('uint8');cv2.imwrite(str(out/'road_texture.png'),atlas)
 ids=np.full(ground.shape,-1,np.int32);ids[ground]=np.arange(ground.sum());quad=ground[:-1,:-1]&ground[1:,:-1]&ground[:-1,1:]&ground[1:,1:];i,j=np.where(quad)
 faces=np.r_[np.c_[ids[i,j],ids[i+1,j],ids[i,j+1]],np.c_[ids[i,j+1],ids[i+1,j],ids[i+1,j+1]]].astype('int32')
 vertices=np.c_[xy[ground],height[ground]].astype('float32');uv=(np.argwhere(ground)+.5)/np.array(ground.shape)
 np.savez_compressed(out/'ground_mesh.npz',vertices=vertices,faces=faces,uv=uv.astype('float32'),colors=texture[ground,::-1]/255.)
 np.savez_compressed(out/'navigation_map.npz',height=height.astype('float32'),reference=height.astype('float32'),safe=safe,ground_mask=ground,body_clear_safe=np.ones(ground.shape,bool),origin=origin,step=step,interpolate_ground=True,aerial_safe=np.ones(ground.shape,bool),surface_top=height.astype('float32'))
 # Legacy obstacle columns are not silently copied into a new coordinate
 # grid; remaining Gaussian support is checked before scene promotion.
 cfg.update(terrain_npz=str(out/'ground_mesh.npz'),navigation_map=str(out/'navigation_map.npz'),terrain_texture=str(out/'road_texture.png'),terrain_double_sided=True,terrain_visible=True,terrain_emissive=True,terrain_representation='inferred_visual_road_proxy',ground_replacement_margin_m=1.05)
 # Visual extent is the full clear factory, not the road raster's rectangle.
 core=cfg.get('cooperation',{}).get('exploration',{}).get('clear_core',{})
 if core.get('clear_core_bounds'):cfg['bounds']=core['clear_core_bounds']
 cfg.pop('obstacle_mesh_npz',None)
 report={'status':'INFERRED_SIMULATION_PROXY_NOT_MEASURED','corridor_source':source,'source_corridors_sha256':hashlib.sha256(Path(corridors).read_bytes()).hexdigest(),'scale_unchanged':cfg['scene_scale'],'height_sources':['PLY centers','two virtual RGB stereo views, not independent physical measurements'],'height_source_tiles':height_source_tiles,'height_profiles':audits,'texture_source_tiles':used,'ground_area':float(ground.sum()*step**2),'safe_before_gaussian_clearance':float(safe.sum()*step**2),'modeled_cleared_road_band_above_and_below_proxy':1.05,'requires_remaining_gaussian_clearance':True,'limits':['corridor centerlines operator inferred from native views','heights smoothed estimates, not surveyed measurements','modeled clear road corridors remove source low clutter inside replacement band; not proof original road is obstacle-free','absolute scale unverified','not a fully automatic semantic road reconstruction']}
 report.update(maximum_grade_adjustment=grade_adjustment,modeled_grade_limit_per_axis=.08)
 (out/'road_proxy_report.json').write_text(json.dumps(report,indent=2));cfg['road_proxy_report']=str(out/'road_proxy_report.json');(out/'scene_config.json').write_text(json.dumps(cfg,indent=2))
 print(json.dumps({k:v for k,v in report.items() if k not in ('height_profiles','corridor_source')}),flush=True)

if __name__=='__main__':
 p=argparse.ArgumentParser()
 for k in ['config','corridors','points','capture','output']:p.add_argument('--'+k,required=True)
 a=p.parse_args();build(a.config,a.corridors,a.points,a.capture,a.output)
