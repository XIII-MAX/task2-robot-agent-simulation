"""Prepare paired CrossFly assets without reconstructing or rescaling its mesh.

The original triangles remain the collision geometry. Low ground faces first
get a DC-color fallback, then a native RGB atlas from the full Gaussian scene.
The same faces are displayed, avoiding a coarse replacement floor.
"""
import argparse,hashlib,json,subprocess,sys
from pathlib import Path
import cv2
import numpy as np
import trimesh
from scipy import ndimage
from scipy.spatial import cKDTree
from PIL import Image
from closed_loop_v8.mesh_support import rasterize_ground,planar_uv
from closed_loop_v8.full_scene import choose_fleet,fleet_sectors,gaussian_world_sigma
from tools_v8.audit_crossfly_assets import header


def prepare(dataset,scene,output,texture_size=4096):
    base=Path(dataset)/scene;out=Path(output).resolve();out.mkdir(parents=True,exist_ok=False)
    mesh=trimesh.load(base/'mesh.ply',process=False)
    vertices=np.asarray(mesh.vertices,dtype=np.float32);faces=np.asarray(mesh.faces,dtype=np.int32)
    centers=mesh.triangles_center;horizontal=np.abs(mesh.face_normals[:,2])>.97
    bins=np.arange(mesh.bounds[0,2]-.1,mesh.bounds[1,2]+.2,.1)
    weights,edges=np.histogram(centers[horizontal,2],bins=bins,weights=mesh.area_faces[horizontal])
    # Prefer the dominant low floor, rather than roofs or table tops.
    weights[(edges[:-1]+edges[1:])/2>np.percentile(vertices[:,2],45)]=0
    i=int(weights.argmax());floor=float((edges[i]+edges[i+1])/2)
    ground_faces=(np.abs(mesh.face_normals[:,2])>.94)&(mesh.triangles[:,:,2].min(axis=1)>floor-.65)&(mesh.triangles[:,:,2].max(axis=1)<floor+.5)
    step=.1;origin=np.floor(mesh.bounds[0,:2]/step)*step
    shape=tuple((np.ceil((mesh.bounds[1,:2]-origin)/step)+1).astype(int))
    h=rasterize_ground(vertices,faces[ground_faces],origin,step,shape)
    observed=np.isfinite(h);nearest=ndimage.distance_transform_edt(~observed,return_distances=False,return_indices=True)
    near_h=h[tuple(nearest)];slope=np.hypot(*np.gradient(near_h,step))
    obstacle=np.zeros(shape,np.uint8);air_obstacle=np.zeros(shape,np.uint8)
    obstacles=mesh.triangles[~ground_faces]
    selected=(obstacles[:,:,2].min(axis=1)<floor+1.15)&(obstacles[:,:,2].max(axis=1)>floor+.10)
    for triangle in obstacles[selected]:
        # OpenCV image columns are world Y, rows world X.
        polygon=np.rint((triangle[:,:2]-origin)/step).astype(np.int32)[:,::-1]
        cv2.fillConvexPoly(obstacle,polygon,1)
    air_selected=(obstacles[:,:,2].min(axis=1)<floor+4.2)&(obstacles[:,:,2].max(axis=1)>floor+2.2)
    for triangle in obstacles[air_selected]:
        polygon=np.rint((triangle[:,:2]-origin)/step).astype(np.int32)[:,::-1]
        cv2.fillConvexPoly(air_obstacle,polygon,1)
    raw=observed&(slope<.25)&~obstacle.astype(bool)
    print('MESH_SUPPORT',int(ground_faces.sum()),'faces',float(raw.sum()*step**2),'area',flush=True)
    count,dtype,offset=header(base/'3dgs.ply')
    data=np.memmap(base/'3dgs.ply',dtype=dtype,mode='r',offset=offset,shape=(count,))
    keep=np.ones(count,bool);color_points=[];color_values=[];removed=0
    for start in range(0,count,150000):
        d=data[start:start+150000];p=np.column_stack([d[k] for k in ('x','y','z')])
        cells=np.rint((p[:,:2]-origin)/step).astype(int)
        inside=np.all((cells>=0)&(cells<np.array(shape)),axis=1);clipped=np.clip(cells,[0,0],np.array(shape)-1)
        grid=tuple(clipped.T);support=inside&observed[grid]
        sig=gaussian_world_sigma(np.column_stack([d[f'scale_{i}'] for i in range(3)]),np.column_stack([d[f'rot_{i}'] for i in range(4)]),np.eye(3),1.)
        # Only floor-level support is replaced. Walls, roofs, distant scenery
        # and trees remain native Gaussians; no whole-scene radius cutoff.
        overlap=support&(np.abs(p[:,2]-near_h[grid])<=3*sig[:,2]+.035)&(p[:,2]<near_h[grid]+.15)&(np.max(sig,axis=1)<.35)
        keep[start:start+len(d)]=~overlap;removed+=int(overlap.sum())
        alpha=1/(1+np.exp(-np.clip(d['opacity'],-50,50)))
        good=support&(np.abs(p[:,2]-near_h[grid])<.10)&(alpha>.1)&(np.max(sig,axis=1)<.12)
        color_points.append(p[good]);color_values.append(np.clip(.5+.28209479177387814*np.column_stack([d[f'f_dc_{i}'] for i in range(3)])[good],0,1))
    points=np.concatenate(color_points);colors=np.concatenate(color_values);tree=cKDTree(points)
    used=np.unique(faces[ground_faces]);low=vertices[used,:2].min(axis=0);high=vertices[used,:2].max(axis=0)
    bounds=[float(low[0]),float(high[0]),float(low[1]),float(high[1])]
    size=int(texture_size);texture=np.empty((size,size,3),np.uint8)
    xs=np.linspace(low[0],high[0],size);ys=np.linspace(low[1],high[1],size)
    residuals=[]
    for first in range(0,size,64):
        xx,yy=np.meshgrid(xs[first:first+64],ys,indexing='ij')
        xy=np.stack([xx.ravel(),yy.ravel()],axis=1);cell=np.clip(np.rint((xy-origin)/step).astype(int),[0,0],np.array(shape)-1)
        q=np.c_[xy,near_h[tuple(cell.T)]]
        distance,index=tree.query(q,k=4,workers=12)
        weight=1/np.maximum(distance,.002)**2;rgb=(colors[index]*weight[:,:,None]).sum(axis=1)/weight.sum(axis=1)[:,None]
        texture[first:first+len(xx)]=(np.clip(rgb,0,1)*255).astype(np.uint8).reshape(len(xx),size,3)
        # Only triangles actually displayed can assess atlas correspondence;
        # empty pixels in the surrounding rectangular atlas are not evidence.
        covered=observed[tuple(cell.T)]
        sampled=covered&(np.arange(len(q))%100==0)
        residuals.extend(distance[sampled,0].tolist())
    Image.fromarray(texture.transpose(1,0,2)[::-1]).save(out/'ground_color_atlas.png')
    np.savez_compressed(out/'ground_mesh.npz',vertices=vertices,faces=faces[ground_faces],uv=planar_uv(vertices,bounds))
    np.savez_compressed(out/'obstacle_mesh.npz',vertices=vertices,faces=faces[~ground_faces])
    # Write a derivative PLY; source assets are immutable.
    filtered=out/'background.ply'
    with (base/'3dgs.ply').open('rb') as f:lines=f.read(offset).decode('ascii').splitlines(keepends=True)
    with filtered.open('wb') as f:
        for line in lines:
            if line.startswith('element vertex '):line=f'element vertex {int(keep.sum())}\n'
            f.write(line.encode('ascii'))
        for start in range(0,count,150000):f.write(data[start:start+150000][keep[start:start+150000]].tobytes())
    print('GROUND_TEXTURED',len(points),'samples',removed,'floor gaussians replaced',flush=True)
    cfg={'scene_id':'crossfly_'+scene,'scene_orientation':[1,0,0,0],'scene_scale':1.,'scene_translation':[0,0,0]}
    from tools_v8.gaussian_clearance import body_exclusion
    body_blocked,body_top,body_report=body_exclusion(filtered,cfg,near_h,raw,origin,step)
    safe=ndimage.distance_transform_edt(raw&~body_blocked&~air_obstacle.astype(bool))*step>=.6
    body_safe=ndimage.distance_transform_edt(~body_blocked)*step>=.5
    labels,_=ndimage.label(safe);sizes=np.bincount(labels.ravel());sizes[0]=0
    largest=sizes.argmax();clearance=ndimage.distance_transform_edt(safe)
    center_cell=np.unravel_index(np.argmax(np.where(labels==largest,clearance,-1)),shape)
    ii,jj=np.indices(shape);spawn_mask=((ii-center_cell[0])**2+(jj-center_cell[1])**2)*step**2<=8**2
    fleet=choose_fleet(near_h,safe,origin,step,10,spawn_mask=spawn_mask)
    top=near_h.copy()
    sectors,paths,lengths=fleet_sectors(fleet,near_h,safe,top,origin,step)
    np.savez_compressed(out/'navigation_map.npz',height=near_h,reference=near_h,safe=safe,origin=origin,step=step,
                        aerial_safe=safe,surface_top=top,body_clear_safe=body_safe,interpolate_ground=False)
    center=np.median(np.array(list(fleet.values())),axis=0)
    cfg.update(scene_usd=str(out/'background.usdz'),terrain_npz=str(out/'ground_mesh.npz'),obstacle_mesh_npz=str(out/'obstacle_mesh.npz'),
        terrain_visible=True,terrain_texture=str(out/'ground_color_atlas.png'),terrain_emissive=True,terrain_double_sided=True,
        navigation_map=str(out/'navigation_map.npz'),starts=fleet,sectors=sectors,sector_routes=paths,
        require_surface_guard=True,require_gaussian_body_guard=True,require_nurec=True,
        surface_representation='provided_mesh_textured_shared_ground',
        gaussian_activity_exclusion={'method':'replace only Gaussian support at supplied ground triangles','original_count':count,'retained':int(keep.sum()),'removed':removed},
        bounds=[float(mesh.bounds[0,0]),float(mesh.bounds[1,0]),float(mesh.bounds[0,1]),float(mesh.bounds[1,1])],
        floor_z=-1000,hide_ground=True,ground_reference_z=floor,altitude_range=[.4,7],
        object_position=[*sectors['G1'][:2],float(near_h[tuple(np.rint((np.array(sectors['G1'][:2])-origin)/step).astype(int))]+.04)],
        sensor_radius={'ground':3.,'aerial':5.},camera_eye=(center+[0,15,10]).tolist(),camera_target=(center+[0,0,.5]).tolist(),
        activity_camera_direction=[0,.8,.6],resolution=[1920,1080],follow_resolution=[1280,720],follow_camera_agents=['G1','U1'],render_aa=0,
        scale_evidence={'status':'provider_coordinates','scale':1.,'metric_calibrated':False,
                        'method':'identity transform of paired scanner exports; source units presumed metres, not surveyed'})
    from closed_loop_v8.presentation import activity_camera
    cfg['activity_camera_padding']=2.5
    cfg['camera_eye'],cfg['camera_target']=activity_camera(cfg)
    (out/'scene_config.json').write_text(json.dumps(cfg,indent=2))
    report={'scene':scene,'original_mesh_faces':len(faces),'ground_faces':int(ground_faces.sum()),'collision_faces':int(ground_faces.sum()+(~ground_faces).sum()),
            'ground_area_m2_assuming_source_metres':float(observed.sum()*step**2),'safe_area_m2_assuming_source_metres':float(safe.sum()*step**2),
            'native_triangle_geometry_preserved':True,'floor_z':floor,'texture_size':[size,size],
            'texture_method':'nearest 4 opacity-qualified source SH0 Gaussian DC colors in 3D; no generated details',
            'texture_sample_distance_percentiles':np.percentile(residuals,[50,95,99]).tolist(),
            'gaussian_body_clearance':body_report,'robot_count':len(fleet),'route_lengths':lengths,'model_requests':0}
    (out/'preparation.json').write_text(json.dumps(report,indent=2))
    subprocess.run(['/home/dataset-assist-0/runtime/nurec-export/bin/python','-m','tools_v8.export_nurec_compat',
                    '--source',str(filtered),'--output',str(out/'background.usdz')],check=True)
    full_native=out/'source_native.usdz'
    cached=Path('/home/dataset-assist-0/datasets/derived/crossfly_native')/(scene+'_compat.usdz')
    if cached.is_file():full_native=cached
    else:
        subprocess.run(['/home/dataset-assist-0/runtime/nurec-export/bin/python','-m','tools_v8.export_nurec_compat',
                        '--source',str(base/'3dgs.ply'),'--output',str(full_native)],check=True)
    subprocess.run([sys.executable,'-u','-m','tools_v8.bake_crossfly_ground','--config',str(out/'scene_config.json'),
                    '--source-visual',str(full_native),'--output',str(out/'native_ground_bake'),'--size',str(size)],check=True)
    from tools_v8.finalize_crossfly_scene import finalize
    finalize(out/'scene_config.json',dataset)
    print('CROSSFLY_PREPARED',json.dumps(report),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--dataset',default='/home/dataset-assist-0/datasets/CrossFly')
    p.add_argument('--scene',default='yingzhouyuan');p.add_argument('--output',required=True);p.add_argument('--texture-size',type=int,default=4096)
    a=p.parse_args();prepare(a.dataset,a.scene,a.output,a.texture_size)
