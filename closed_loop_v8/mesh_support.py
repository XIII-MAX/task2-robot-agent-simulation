"""Triangle-backed height queries; unobserved space stays unknown."""
import numpy as np


def planar_uv(vertices,bounds):
    b=np.asarray(bounds,dtype=float)
    if b.shape!=(4,) or b[1]<=b[0] or b[3]<=b[2]:raise ValueError('invalid texture bounds')
    return ((np.asarray(vertices)[:,:2]-b[[0,2]])/(b[[1,3]]-b[[0,2]])).astype(np.float32)


def rasterize_ground(vertices,faces,origin,step,shape):
    """Interpolate actual triangles at grid samples, never across a hole."""
    vertices=np.asarray(vertices);faces=np.asarray(faces,dtype=int);origin=np.asarray(origin)
    height=np.full(shape,np.nan,np.float32)
    for triangle in vertices[faces]:
        xy=triangle[:,:2];low=np.maximum(0,np.ceil((xy.min(axis=0)-origin)/step-1e-6).astype(int))
        high=np.minimum(shape,np.floor((xy.max(axis=0)-origin)/step+1e-6).astype(int)+1)
        if np.any(high<=low):continue
        edge=np.column_stack([xy[1]-xy[0],xy[2]-xy[0]])
        if abs(np.linalg.det(edge))<1e-10:continue
        i,j=np.meshgrid(np.arange(low[0],high[0]),np.arange(low[1],high[1]),indexing='ij')
        points=np.stack([origin[0]+i*step,origin[1]+j*step],axis=-1)
        bary=(points-xy[0])@np.linalg.inv(edge).T
        inside=(bary[...,0]>=-1e-5)&(bary[...,1]>=-1e-5)&(bary.sum(axis=-1)<=1+1e-5)
        z=triangle[0,2]+bary[...,0]*(triangle[1,2]-triangle[0,2])+bary[...,1]*(triangle[2,2]-triangle[0,2])
        old=height[i,j]
        # Overlapping support keeps the highest walkable surface; higher
        # levels are selected separately before this routine is called.
        height[i,j]=np.where(inside,np.fmax(old,z),old)
    return height
