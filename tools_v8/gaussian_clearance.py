"""Conservative body-volume exclusion from remaining visible Gaussian support."""
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from closed_loop_v8.geometry import quaternion_matrix
from closed_loop_v8.full_scene import gaussian_world_sigma


def body_exclusion(ply,cfg,height,ground,origin,step):
    with Path(ply).open('rb') as f:
        fields=[];count=None
        while True:
            line=f.readline().decode('ascii').strip();words=line.split()
            if words[:2]==['element','vertex']:count=int(words[2])
            if words[:1]==['property']:
                if words[1]!='float':raise ValueError('expected float Gaussian attributes')
                fields.append((words[2],'<f4'))
            if line=='end_header':break
        offset=f.tell()
    data=np.memmap(ply,dtype=np.dtype(fields),mode='r',offset=offset,shape=(count,))
    cells=np.argwhere(ground);xy=np.asarray(origin)+cells*step;z=height[tuple(cells.T)];tree=cKDTree(xy)
    rotation=quaternion_matrix(cfg['scene_orientation']);scale=cfg['scene_scale'];translation=np.array(cfg['scene_translation'])
    excluded=np.zeros(ground.shape,bool);top=np.full(ground.shape,-np.inf,np.float32);candidates=0
    for start in range(0,count,100000):
        d=data[start:start+100000];alpha=1/(1+np.exp(-np.clip(d['opacity'],-50,50)));d=d[alpha>.2]
        p=np.column_stack([d[k] for k in ['x','y','z']])@rotation.T*scale+translation
        sig=gaussian_world_sigma(np.column_stack([d[f'scale_{i}'] for i in range(3)]),np.column_stack([d[f'rot_{i}'] for i in range(4)]),rotation,scale)
        distance,index=tree.query(p[:,:2],workers=4)
        relevant=(distance<=3*np.linalg.norm(sig[:,:2],axis=1)+step)&(p[:,2]-3*sig[:,2]<=z[index]+.95)&(p[:,2]+3*sig[:,2]>=z[index]+.18)
        for center,sigma in zip(p[relevant],sig[relevant]):
            candidates+=1;radius=3*sigma[:2]+step*.71
            low=np.maximum(0,np.floor((center[:2]-radius-origin)/step).astype(int));high=np.minimum(ground.shape,np.ceil((center[:2]+radius-origin)/step).astype(int)+1)
            if np.any(high<=low):continue
            xx=origin[0]+np.arange(low[0],high[0])*step;yy=origin[1]+np.arange(low[1],high[1])*step
            ellipse=((xx[:,None]-center[0])/radius[0])**2+((yy[None,:]-center[1])/radius[1])**2<=1
            sl=np.s_[low[0]:high[0],low[1]:high[1]]
            hit=ellipse&ground[sl]&(center[2]-3*sigma[2]<=height[sl]+.95)&(center[2]+3*sigma[2]>=height[sl]+.18)
            excluded[sl] |= hit;top[sl]=np.maximum(top[sl],np.where(hit,center[2]+3*sigma[2],-np.inf))
    return excluded,top,{'source_remaining_gaussians':str(ply),'minimum_opacity':.2,'support_sigma':3,
        'body_band_above_ground_m':[.18,.95],'candidate_gaussians':candidates,'excluded_ground_m2':float(excluded.sum()*step**2)}
