"""Auditable scale estimates and conservative geometry-backed route checks."""
import hashlib
import heapq
import json
import math
import numpy as np


def cache_key(source_sha256,parameters):
    return hashlib.sha256(json.dumps({'source':source_sha256,'parameters':parameters},sort_keys=True,allow_nan=False).encode()).hexdigest()


def estimate_scale(objects,prior_length=4.5,prior_uncertainty=.2,minimum_objects=3):
    unique=[]
    for obj in objects:
        length=float(obj['length_source']);center=np.asarray(obj['center_source'],dtype=float)
        if not math.isfinite(length) or length<=0 or center.shape!=(3,) or not np.isfinite(center).all():continue
        if any(np.linalg.norm(center[:2]-np.array(x['center_source'])[:2])<min(length,x['length_source'])/2 for x in unique):continue
        unique.append(obj)
    if len(unique)<minimum_objects:raise ValueError('insufficient independent scale references')
    values=np.array([prior_length/x['length_source'] for x in unique]);median=float(np.median(values))
    # A median alone can hide disagreement when one cluster dominates.
    spread=float(np.quantile(np.abs(values-median),.8)/median)
    if spread>.2:raise ValueError('scale references disagree')
    uncertainty=max(prior_uncertainty,spread*2)
    return {'status':'estimated','scale':median,'interval':[median*(1-uncertainty),median*(1+uncertainty)],
            'metric_calibrated':False,'method':'semantic vehicle length prior + virtual stereo',
            'prior_length_m':prior_length,'relative_uncertainty':uncertainty,'independent_objects':len(unique),
            'objects':unique}


class NavigationError(ValueError):
    pass


class SurfaceMap:
    def __init__(self,height,safe,origin,step,reference=None,aerial_safe=None,surface_top=None,body_clear_safe=None):
        self.height=np.asarray(height,dtype=float);self.safe=np.asarray(safe,dtype=bool)
        self.origin=np.array(origin,dtype=float);self.step=float(step)
        self.reference=self.height if reference is None else np.asarray(reference,dtype=float)
        self.aerial_safe=None if aerial_safe is None else np.asarray(aerial_safe,dtype=bool)
        self.surface_top=self.height if surface_top is None else np.asarray(surface_top,dtype=float)
        self.body_clear_safe=None if body_clear_safe is None else np.asarray(body_clear_safe,dtype=bool)
        self.interpolate_ground=False
        self.smooth_routes=False
        self.tracking_support_safe=None
        self.patrol_masks={}
        if self.height.ndim!=2 or self.height.shape!=self.safe.shape or self.reference.shape!=self.height.shape or self.step<=0:
            raise ValueError('invalid surface grid')
        self.safe &= np.isfinite(self.height)&np.isfinite(self.reference)

    @classmethod
    def load(cls,path):
        with np.load(path,allow_pickle=False) as d:
            result=cls(d['height'],d['safe'],d['origin'],float(d['step']),d['reference'],
                d['aerial_safe'] if 'aerial_safe' in d else None,d['surface_top'] if 'surface_top' in d else None,
                d['body_clear_safe'] if 'body_clear_safe' in d else None)
            result.interpolate_ground=bool(d['interpolate_ground']) if 'interpolate_ground' in d else False
            result.smooth_routes=bool(d['smooth_routes']) if 'smooth_routes' in d else False
            if 'tracking_support_safe' in d:
                support=np.asarray(d['tracking_support_safe'],bool)
                if support.shape!=result.safe.shape or np.any(result.safe&~support):raise ValueError('invalid tracking support reserve')
                result.tracking_support_safe=support.copy()
            result.patrol_masks={key.removeprefix('patrol_mask_'):d[key].copy() for key in d.files if key.startswith('patrol_mask_')}
            return result

    def cell(self,xy):return tuple(np.rint((np.asarray(xy)-self.origin)/self.step).astype(int))
    def is_safe(self,xy):
        p=self.cell(xy)
        return all(0<=p[i]<self.safe.shape[i] for i in (0,1)) and bool(self.safe[p])
    def body_is_clear(self,xy):
        p=self.cell(xy)
        return self.body_clear_safe is not None and all(0<=p[i]<self.safe.shape[i] for i in (0,1)) and bool(self.body_clear_safe[p])
    def aerial_is_safe(self,xy):
        p=self.cell(xy)
        return self.aerial_safe is not None and all(0<=p[i]<self.safe.shape[i] for i in (0,1)) and bool(self.aerial_safe[p])
    def z(self,xy,reference=False,kind='ground'):
        p=self.cell(xy)
        if not all(0<=p[i]<self.safe.shape[i] for i in (0,1)):raise ValueError('outside geometry coverage')
        values=self.surface_top if kind=='aerial' else self.reference if reference else self.height
        z=values[p]
        if self.interpolate_ground and kind=='ground':
            uv=(np.asarray(xy)-self.origin)/self.step;i,j=np.floor(uv).astype(int);u,v=uv-[i,j]
            if 0<=i<values.shape[0]-1 and 0<=j<values.shape[1]-1:
                a,b,c,d=values[i,j],values[i+1,j],values[i,j+1],values[i+1,j+1]
                z=a+u*(b-a)+v*(c-a) if u+v<=1 else d+(1-u)*(c-d)+(1-v)*(b-d)
        if not np.isfinite(z):raise ValueError('unobserved surface')
        return float(z)
    def contact_ok(self,position,bottom_offset=.250943615,tolerance=.08):
        return self.is_safe(position[:2]) and abs(position[2]-bottom_offset-self.z(position[:2],reference=True))<=tolerance

    def plan(self,start,goal,kind='ground',actor=None):
        mask=self.safe.copy()
        if kind=='aerial':
            # Reuse the AGV map with a smaller aerial footprint. A0.2m dilation
            # retains at least0.27m of the original0.55m obstacle clearance.
            if self.aerial_safe is not None:mask=self.aerial_safe.copy()
            else:
                for _ in range(int(.2/self.step)):
                    padded=np.pad(mask,1);mask=np.logical_or.reduce([padded[i:i+mask.shape[0],j:j+mask.shape[1]] for i in range(3) for j in range(3)])
            mask &= np.isfinite(self.surface_top)
        heights=self.surface_top if kind=='aerial' else self.height
        if actor in self.patrol_masks:mask &= self.patrol_masks[actor]
        def allowed(p):return all(0<=p[i]<mask.shape[i] for i in (0,1)) and bool(mask[p])
        if not allowed(self.cell(goal[:2])):raise NavigationError('unsupported_endpoint')
        if not allowed(self.cell(start[:2])):
            if kind!='ground' or self.tracking_support_safe is None:raise NavigationError('unsupported_endpoint')
            import copy
            from .road_navigation import tracking_start_anchor
            recovery=copy.copy(self);recovery.safe=mask
            if actor in self.patrol_masks:recovery.tracking_support_safe=self.tracking_support_safe&self.patrol_masks[actor]
            anchor=tracking_start_anchor(recovery,start)
            return [[float(start[0]),float(start[1]),self.z(start[:2])]]+self.plan(anchor,goal,kind=kind,actor=actor)
        if kind=='aerial':
            first=np.array(self.cell(start[:2]));last=np.array(self.cell(goal[:2]))
            samples=np.rint(np.linspace(first,last,int(np.max(np.abs(last-first))*4)+2)).astype(int)
            direct=True
            for p,q in zip(samples,samples[1:]):
                if not allowed(tuple(q)):direct=False;break
                if abs(heights[tuple(q)]-heights[tuple(first)])>1e-6:direct=False;break
                if np.all(p!=q) and (not mask[p[0],q[1]] or not mask[q[0],p[1]]):direct=False;break
            if direct:
                return [[float(p[0]),float(p[1]),float(heights[self.cell(p[:2])])] for p in (start,goal)]
        first,last=self.cell(start[:2]),self.cell(goal[:2]);cost={first:0.};parent={};queue=[(0.,first)]
        while queue:
            _,p=heapq.heappop(queue)
            if p==last:break
            for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                q=(p[0]+dx,p[1]+dy)
                if not allowed(q):continue
                if dx and dy and (not mask[p[0]+dx,p[1]] or not mask[p[0],p[1]+dy]):continue
                value=cost[p]+math.hypot(dx,dy)+abs(heights[q]-heights[p])/self.step
                if value<cost.get(q,float('inf')):
                    cost[q]=value;parent[q]=p;heapq.heappush(queue,(value+math.dist(q,last),q))
        if last not in cost:raise NavigationError('no_supported_route')
        cells=[last]
        while cells[-1]!=first:cells.append(parent[cells[-1]])
        cells.reverse()
        # Only skip collinear cells. Every turn keeps the checked grid corridor.
        reduced=[]
        for i,p in enumerate(cells):
            if 0<i<len(cells)-1 and np.array_equal(np.array(p)-cells[i-1],np.array(cells[i+1])-p):continue
            xy=self.origin+np.array(p)*self.step;reduced.append([float(xy[0]),float(xy[1]),float(heights[p])])
        if self.smooth_routes and kind=='ground':
            from .road_navigation import smooth_route
            return smooth_route(self,reduced)
        return reduced
