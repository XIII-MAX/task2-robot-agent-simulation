"""Fuse every scene tile into one shared-coordinate ground/obstacle atlas."""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np
from scipy import ndimage
from scipy.stats import binned_statistic_2d
from scipy.interpolate import RegularGridInterpolator
from closed_loop_v8.full_scene import choose_fleet
from closed_loop_v8.scene_automation import SurfaceMap
from tools_v8.build_surface_scene import fit_road_plane


def raster(points,colors,excluded,x,y):
    nx,ny=len(x)-1,len(y)-1;step=x[1]-x[0]
    cell=np.floor((points[:,:2]-[x[0],y[0]])/step).astype(int);valid=np.all((cell>=0)&(cell<[nx,ny]),axis=1)
    cell=cell[valid];p=points[valid];c=colors[valid];e=excluded[valid];key=cell[:,0]*ny+cell[:,1];size=nx*ny
    count=np.bincount(key,minlength=size);den=np.maximum(count,1)
    mean=np.bincount(key,weights=p[:,2],minlength=size)/den
    std=np.sqrt(np.maximum(0,np.bincount(key,weights=p[:,2]**2,minlength=size)/den-mean**2));mean[count==0]=np.nan
    color=np.stack([np.bincount(key,weights=c[:,i],minlength=size)/den for i in range(3)],axis=1)
    ex=np.bincount(key,weights=e,minlength=size)/den
    return mean.reshape(nx,ny),std.reshape(nx,ny),count.reshape(nx,ny),color.reshape(nx,ny,3),ex.reshape(nx,ny)


def build(index_path,capture,evidence_path,output,count=10,step=.2):
    index=json.loads(Path(index_path).read_text());evidence=json.loads(Path(evidence_path).read_text());scale=evidence['scale']
    if evidence.get('status')!='estimated' or not np.isfinite(scale) or scale<=0:raise ValueError('no accepted automatic scale evidence')
    out=Path(output).resolve();out.mkdir(parents=True,exist_ok=False);root=Path(capture);bounds=np.array(index['bounds_source'])*scale
    x=np.arange(bounds[0],bounds[1]+step,step);y=np.arange(bounds[2],bounds[3]+step,step);shape=(len(x)-1,len(y)-1)
    xx,yy=np.meshgrid(x[:-1]+step/2,y[:-1]+step/2,indexing='ij');origin=[float(x[0]+step/2),float(y[0]+step/2)]
    sample=np.load(Path(index_path).parent/'sample.npz');points=sample['xyz'][sample['qualified']]*scale
    coarse=max(index['tile_width_source']*scale/6,step*4);cx=np.arange(x[0],x[-1]+coarse,coarse);cy=np.arange(y[0],y[-1]+coarse,coarse)
    dtm=binned_statistic_2d(points[:,0],points[:,1],points[:,2],statistic=lambda z:np.percentile(z,10),bins=[cx,cy]).statistic
    good=np.isfinite(dtm);nearest=ndimage.distance_transform_edt(~good,return_distances=False,return_indices=True)
    dtm=ndimage.grey_opening(ndimage.median_filter(dtm[tuple(nearest)],size=3),size=(5,5))
    interpolate=RegularGridInterpolator((cx[:-1]+coarse/2,cy[:-1]+coarse/2),dtm,bounds_error=False,fill_value=None)
    base=interpolate(np.c_[xx.ravel(),yy.ravel()]).reshape(shape).astype('float32')
    ground_sum=np.zeros(shape,dtype='float64');weight=np.zeros(shape,dtype='float32');color_sum=np.zeros((*shape,3),dtype='float32')
    observed=np.zeros(shape,bool);obstacle=np.zeros(shape,bool);top=np.full(shape,-np.inf,dtype='float32');records=[]
    for number,tile in enumerate(index['tiles']):
        p=root/tile['tile_id'];margin=tile['width']*.15*scale;o=np.array(tile['origin'])*scale;w=tile['width']*scale
        i0=max(0,int(np.floor((o[0]-margin-x[0])/step)));i1=min(shape[0],int(np.ceil((o[0]+w+margin-x[0])/step)))
        j0=max(0,int(np.floor((o[1]-margin-y[0])/step)));j1=min(shape[1],int(np.ceil((o[1]+w+margin-y[0])/step)))
        sl=np.s_[i0:i1,j0:j1];tx=x[i0:i1+1];ty=y[j0:j1+1];local_base=base[sl];lx=xx[sl];ly=yy[sl]
        try:
            rasters=[]
            for pair in (0,1):
                data=np.load(p/f'surface_{pair}.npz');v=data['valid'][::2,::2];xyz=data['xyz'][::2,::2][v]*scale
                rgb=data['color'][::2,::2][v];exclude=data['excluded'][::2,::2][v]
                finite=np.isfinite(xyz).all(axis=1)&(xyz[:,2]>np.percentile(points[:,2],.1)-3)&(xyz[:,2]<np.percentile(points[:,2],99.9)+3)
                rasters.append(raster(xyz[finite],rgb[finite],exclude[finite],tx,ty))
            a,b=rasters;h0,s0,n0,c0,e0=a;h1,s1,n1,c1,e1=b
            known=(n0>=2)&(n1>=2)&np.isfinite(h0)&np.isfinite(h1)
            stable=known&(np.abs(h0-h1)<.5)&(s0<.5)&(s1<.5)
            mean=(h0+h1)/2;high=stable&(mean-local_base>.6)
            obs=high|(known&((e0>.12)|(e1>.12))&(mean-local_base>.15))
            observed[sl] |= stable;obstacle[sl] |= obs;top[sl]=np.maximum(top[sl],np.where(stable,mean+.12,-np.inf))
            near=stable&(np.abs(mean-local_base)<1.5)&(e0<.12)&(e1<.12)
            planes=[]
            for h in (h0,h1):planes.append(fit_road_plane(np.c_[lx[near],ly[near],h[near]]))
            model0=planes[0][0]*lx+planes[0][1]*ly+planes[0][2];model1=planes[1][0]*lx+planes[1][1]*ly+planes[1][2]
            model=(model0+model1)/2
            support0=near&(np.abs(h0-model0)<.22);support1=near&(np.abs(h1-model1)<.22)
            road=(ndimage.distance_transform_edt(~support0)*step<=.4)&(ndimage.distance_transform_edt(~support1)*step<=.4)
            road &= ~obs&(e0<.12)&(e1<.12)&(np.abs(model-local_base)<1.5)&(np.abs(model0-model1)<.6)
            radial=np.maximum(.05,1-np.maximum(np.abs(lx-(o[0]+w/2)),np.abs(ly-(o[1]+w/2)))/(w/2+margin))
            weights=radial*road;ground_sum[sl]+=np.nan_to_num(model)*weights;weight[sl]+=weights
            color_sum[sl] += np.nan_to_num((c0+c1)/2)*weights[:,:,None]
            records.append({'tile_id':tile['tile_id'],'status':'processed','surface_cells':int(stable.sum()),'ground_cells':int(road.sum()),'obstacle_cells':int(obs.sum())})
        except Exception as exc:
            records.append({'tile_id':tile['tile_id'],'status':'ground_rejected','error':str(exc)[:200]})
        print('FULL_ATLAS_TILE',number+1,len(index['tiles']),json.dumps(records[-1]),flush=True)
        (out/'build_progress.json').write_text(json.dumps({'expected':len(index['tiles']),'records':records},indent=2))
    ground=weight>.01;raw=ground_sum/np.maximum(weight,.001)
    if not ground.any():raise ValueError('full scene contains no supported ground')
    nearest=ndimage.distance_transform_edt(~ground,return_distances=False,return_indices=True)
    filled=raw[tuple(nearest)];smooth=ndimage.gaussian_filter(filled,sigma=1)
    ground &= ~ndimage.binary_dilation(obstacle,iterations=1)
    labels,n=ndimage.label(ground);sizes=np.bincount(labels.ravel());sizes[0]=0;ground &= sizes[labels]>=max(16,int(2/step**2))
    slope=np.hypot(*np.gradient(smooth,step));road=ground&(slope<.20)
    safe=ndimage.distance_transform_edt(road)*step>=.65
    if safe.sum()<100:raise ValueError('no supported global fleet spawn area')
    height=np.where(ground,smooth,base).astype('float32');surface_top=np.maximum(height,np.where(np.isfinite(top),top,height)).astype('float32')
    aerial_safe=observed|ground;reference=height.copy()
    color=color_sum/np.maximum(weight[:,:,None],.001);color=color[:,:,::-1]/255.
    ids=np.full(shape,-1,dtype='int32');ids[ground]=np.arange(ground.sum(),dtype='int32')
    vertices=np.c_[xx[ground],yy[ground],height[ground]].astype('float32');colors=color[ground].astype('float32')
    quad=ground[:-1,:-1]&ground[1:,:-1]&ground[:-1,1:]&ground[1:,1:];i,j=np.where(quad)
    faces=np.r_[np.c_[ids[i,j],ids[i+1,j],ids[i,j+1]],np.c_[ids[i,j+1],ids[i+1,j],ids[i+1,j+1]]].astype('int32')
    np.savez_compressed(out/'ground_mesh.npz',vertices=vertices,faces=faces,colors=colors)
    np.savez_compressed(out/'navigation_map.npz',height=height,safe=safe,reference=reference,origin=origin,step=step,
                        aerial_safe=aerial_safe,surface_top=surface_top,ground_mask=ground,obstacle=obstacle)
    # Conservative observed obstacle columns, with shared vertices per cell;
    # no invented walkable floor under unseen roofs or vegetation.
    cells=np.argwhere(obstacle&np.isfinite(top));ov=[];of=[]
    for a,b in cells:
        px,py=xx[a,b],yy[a,b];low=float(base[a,b]-.1);high=max(low+.25,float(top[a,b]));s=step/2;start=len(ov)
        ov.extend([[px-s,py-s,high],[px+s,py-s,high],[px+s,py+s,high],[px-s,py+s,high],
                   [px-s,py-s,low],[px+s,py-s,low],[px+s,py+s,low],[px-s,py+s,low]])
        of.extend([[start,start+1,start+2],[start,start+2,start+3]])
        for side,(di,dj) in enumerate([(0,-1),(1,0),(0,1),(-1,0)]):
            na,nb=a+di,b+dj
            if 0<=na<shape[0] and 0<=nb<shape[1] and obstacle[na,nb] and abs(float(top[na,nb])-high)<.3:continue
            c=side;d=(side+1)%4;of.extend([[start+c,start+c+4,start+d],[start+d,start+c+4,start+d+4]])
    np.savez_compressed(out/'obstacle_mesh.npz',vertices=np.array(ov,dtype='float32').reshape(-1,3),faces=np.array(of,dtype='int32').reshape(-1,3))
    fleet=choose_fleet(height,safe,origin,step,count=count);nav=SurfaceMap(height,safe,origin,step,reference);sectors={};paths={}
    component,cn=ndimage.label(safe);free=np.argwhere(safe)
    for actor,position in fleet.items():
        cell=nav.cell(position[:2]);region=free[component[tuple(free.T)]==component[cell]];dist=np.linalg.norm((region-cell)*step,axis=1)
        limit=16 if actor=='G1' else 8
        candidates=region[(dist>2)&(dist<limit)]
        if not len(candidates):candidates=region
        target=candidates[np.argmax(np.linalg.norm((candidates-cell)*step,axis=1))];xy=(np.array(origin)+target*step).tolist()
        sectors[actor]=xy if actor.startswith('G') else xy+[float(surface_top[tuple(target)]+3.+.3*(int(actor[1:])%3))]
        paths[actor]=nav.plan(position[:2],xy)
    target_actor=f'G{(count+1)//2}';target=sectors[target_actor][:2];floor=float(np.min(height[safe]));allz=float(np.max(surface_top[aerial_safe]))
    center=(np.array([bounds[0]+bounds[1],bounds[2]+bounds[3]])/2).tolist();span=max(bounds[1]-bounds[0],bounds[3]-bounds[2])
    cfg={'scene_id':index['scene_id'],'scene_usd':index['visual_usd'],'scene_scale':scale,
         'scene_translation':(np.array(index['translation_source'])*scale).tolist(),'scene_orientation':index['orientation'],
         'terrain_npz':str(out/'ground_mesh.npz'),'obstacle_mesh_npz':str(out/'obstacle_mesh.npz'),'navigation_map':str(out/'navigation_map.npz'),
         'terrain_visible':True,'terrain_emissive':True,'surface_representation':'full_scene_shared_ground_mesh_with_obstacle_proxies',
         'require_surface_guard':True,'floor_z':float(base.min()-10),'hide_ground':True,'ground_reference_z':floor,
         'altitude_range':[1.,max(12.,allz-floor+15)],'starts':fleet,'sectors':sectors,'object_position':target+[nav.z(target)+.06],
         'bounds':bounds.tolist(),'sensor_radius':{'ground':1.6,'aerial':6.},'collision_boxes':[],'dynamic_boxes':[],
         'camera_eye':center+[floor+max((bounds[1]-bounds[0])*.95,(bounds[3]-bounds[2])*1.65)],'camera_target':center+[floor],
         'resolution':[1280,720],'follow_camera_agents':['G1','U1'],'max_agent_rounds':6,'wall_time_budget_seconds':1200,
         'scale_note':'Automatic learned metric prior, reference-calibrated with semantic vehicle evidence; low confidence; not measured scale',
         'scale_evidence':evidence,'collision_note':'Full indexed scene processed; observed shared ground mesh, conservative obstacle proxies, unknown cells forbidden'}
    (out/'scene_config.json').write_text(json.dumps(cfg,indent=2))
    areas={'indexed_bbox_m2':float(np.prod([bounds[1]-bounds[0],bounds[3]-bounds[2]])),'observed_m2':float(observed.sum()*step**2),
           'shared_ground_m2':float(ground.sum()*step**2),'ground_navigable_m2':float(safe.sum()*step**2),
           'obstacle_proxy_m2':float(obstacle.sum()*step**2),'unknown_m2':float((~observed&~ground).sum()*step**2)}
    result={'scene_id':index['scene_id'],'expected_tiles':len(index['tiles']),'attempted_tiles':len(records),
            'processed_tiles':sum(r['status']=='processed' for r in records),'rejected_tiles':sum(r['status']!='processed' for r in records),'tiles':records,
            'scale_evidence':evidence,'grid_shape':list(shape),'grid_step_m':step,'areas':areas,'fleet_count':len(fleet),
            'ground_components':int(ndimage.label(safe)[1]),'ground_mesh_vertices':len(vertices),'ground_mesh_triangles':len(faces),
            'obstacle_triangles':len(of),'starts':fleet,'route_lengths_m':{a:float(sum(np.linalg.norm(np.array(v[:2])-u[:2]) for u,v in zip(path,path[1:]))) for a,path in paths.items()}}
    (out/'coverage_report.json').write_text(json.dumps(result,indent=2));(out/'planned_routes.json').write_text(json.dumps(paths,indent=2))
    image=np.zeros((*shape,3),dtype='uint8');image[observed]=(65,65,65);image[obstacle]=(60,80,190);image[ground]=(130,145,140);image[safe]=(50,200,60)
    cv2.imwrite(str(out/'coverage_map.png'),cv2.rotate(image,cv2.ROTATE_90_COUNTERCLOCKWISE))
    print('FULL_SCENE_ATLAS_READY',json.dumps({k:v for k,v in result.items() if k not in ['tiles','scale_evidence','starts']}),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--index',required=True);p.add_argument('--capture',required=True);p.add_argument('--scale-evidence',required=True);p.add_argument('--output',required=True);p.add_argument('--robots',type=int,default=10);p.add_argument('--step',type=float,default=.2)
    a=p.parse_args();build(a.index,a.capture,a.scale_evidence,a.output,a.robots,a.step)
