"""Scene-independent frame, full-area indexing, and physical fleet placement."""
import numpy as np


def gaussian_world_sigma(log_scales,quaternions,scene_rotation,scale):
    """Axis-aligned standard deviations of rotated anisotropic Gaussians."""
    q=np.asarray(quaternions,dtype=float);q=q/np.maximum(np.linalg.norm(q,axis=1,keepdims=True),1e-12)
    w,x,y,z=q.T
    r=np.stack([1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y),
                2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x),
                2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)],axis=1).reshape(-1,3,3)
    world=np.einsum('ij,njk->nik',scene_rotation,r)
    return np.sqrt(np.sum((world*np.exp(np.clip(log_scales,-30,20))[:,None,:]*scale)**2,axis=2))


def infer_frame(points,up_hint=(0,-1,0)):
    p=np.asarray(points,dtype=float);p=p[np.isfinite(p).all(axis=1)]
    lo,hi=np.percentile(p,[5,95],axis=0);core=p[np.all((p>=lo)&(p<=hi),axis=1)]
    if len(core)<100:raise ValueError('not enough finite scene geometry')
    _,vectors=np.linalg.eigh(np.cov(core.T));up=vectors[:,0]
    if up@up_hint<0:up=-up
    x=vectors[:,-1];x-=up*(x@up);x/=np.linalg.norm(x)
    if x[0]<0:x=-x
    y=np.cross(up,x);y/=np.linalg.norm(y);rotation=np.stack([x,y,up])
    aligned=p@rotation.T;translation=-np.array([*np.median(aligned[:,:2],axis=0),np.percentile(aligned[:,2],10)])
    return rotation,translation


def make_tile_index(points,width,minimum_samples=50):
    p=np.asarray(points);keys=np.floor(p[:,:2]/width).astype(int)
    unique,inverse,count=np.unique(keys,axis=0,return_inverse=True,return_counts=True)
    result=[]
    for index,(key,n) in enumerate(zip(unique,count)):
        if n<minimum_samples:continue
        q=p[inverse==index];origin=key*width
        result.append({'tile_id':f'{key[0]:+04d}_{key[1]:+04d}','grid':key.tolist(),'origin':origin.tolist(),
                       'width':float(width),'center':(origin+width/2).tolist(),'point_count':int(n),
                       'z_low':float(np.percentile(q[:,2],10)),'z_median':float(np.median(q[:,2]))})
    return result


def choose_fleet(height,safe,origin,step,count=10,spawn_mask=None):
    from scipy import ndimage
    if type(count) is not int or count<2:raise ValueError('fleet requires at least two physical robots')
    mask=np.asarray(safe,dtype=bool)&np.isfinite(height)
    labels,_=ndimage.label(mask)
    candidates=mask if spawn_mask is None else mask&np.asarray(spawn_mask,dtype=bool)
    sizes=np.bincount(labels[candidates],minlength=int(labels.max())+1);sizes[0]=0
    # A spawn needs room for a useful route, not just an isolated safe pixel.
    useful=candidates&(sizes[labels]>=max(25,int(4/step**2)))
    cells=np.argwhere(useful);stride=max(1,int(np.ceil(len(cells)/10000)));cells=cells[::stride]
    if len(cells)<count:raise ValueError('insufficient supported spawn positions')
    xy=np.asarray(origin)+cells*step;ground_count=(count+1)//2;air_count=count-ground_count
    largest=int(np.argmax(sizes));clearance=ndimage.distance_transform_edt(mask)
    score=clearance[tuple(cells.T)];score[labels[tuple(cells.T)]!=largest]=-1
    selected=[int(np.argmax(score))];distance=np.linalg.norm(xy-xy[selected[0]],axis=1)
    for _ in range(max(ground_count,air_count)-1):
        i=int(np.argmax(distance))
        if distance[i]<2.:raise ValueError('cannot separate physical robots by two metres')
        selected.append(i);distance=np.minimum(distance,np.linalg.norm(xy-xy[i],axis=1))
    fleet={}
    for i,index in enumerate(selected[:ground_count]):
        cell=tuple(cells[index]);fleet[f'G{i+1}']=[*map(float,xy[index]),float(height[cell]+.29)]
    for i,index in enumerate(selected[:air_count]):
        cell=tuple(cells[index]);fleet[f'U{i+1}']=[*map(float,xy[index]),float(height[cell]+3.+.3*(i%3))]
    return fleet


def fleet_sectors(fleet,height,safe,surface_top,origin,step,separation=1.8):
    """Keep patrol routes inside separated Voronoi cores, avoiding head-on goals."""
    from scipy import ndimage
    from .scene_automation import SurfaceMap
    ground_ids=[a for a in fleet if a.startswith('G')];starts=np.array([fleet[a][:2] for a in ground_ids])
    free=np.argwhere(safe);xy=np.array(origin)+free*step;distances=np.linalg.norm(xy[:,None,:]-starts[None,:,:],axis=2)
    sectors={};paths={};lengths={}
    for actor,position in fleet.items():
        owner=ground_ids.index('G'+actor[1:]);others=np.delete(distances,owner,axis=1)
        owned=np.min(others,axis=1)-distances[:,owner]>=separation if len(ground_ids)>1 else np.ones(len(free),bool)
        mask=np.zeros_like(safe);mask[tuple(free[owned].T)]=True
        nav=SurfaceMap(height,mask,origin,step);cell=nav.cell(position[:2]);labels,_=ndimage.label(mask)
        region=free[owned&(labels[tuple(free.T)]==labels[cell])];distance=np.linalg.norm((region-cell)*step,axis=1)
        candidates=region[(distance>1)&(distance<6)]
        if not len(candidates):raise ValueError(f'{actor}: insufficient supported separated patrol territory')
        target=candidates[np.argmax(np.linalg.norm((candidates-cell)*step,axis=1))];goal=(np.array(origin)+target*step).tolist()
        path=nav.plan(position[:2],goal)
        if actor.startswith('U'):
            for waypoint in path:waypoint[2]=float(surface_top[nav.cell(waypoint[:2])])
        sectors[actor]=goal if actor.startswith('G') else goal+[float(surface_top[tuple(target)]+3+.3*((int(actor[1:])-1)%3))]
        paths[actor]=path;lengths[actor]=float(sum(np.linalg.norm(np.array(v[:2])-u[:2]) for u,v in zip(path,path[1:])))
    return sectors,paths,lengths
