"""Quality-aware deployment, complete connected-region plans, measured footprint progress."""
from collections import deque
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
from scipy.optimize import linear_sum_assignment


def quality_anchors(rows,allowed,origin,step,count,minimum_distance=6.):
    grouped={}
    for row in rows:grouped.setdefault(row['candidate'],[]).append(row)
    candidates=[]
    for key,views in grouped.items():
        cell=tuple(views[0]['cell'])
        if not allowed[cell] or len(views)<4:continue
        best=max(views,key=lambda v:v['score'])
        candidates.append(dict(candidate=key,cell=list(cell),quality_mean=float(np.mean([v['score'] for v in views])),heading_rad=best['heading_rad']))
    selected=[]
    for row in sorted(candidates,key=lambda r:r['quality_mean'],reverse=True):
        p=np.asarray(origin)+np.asarray(row['cell'])*step
        if any(np.linalg.norm(p-(np.asarray(origin)+np.asarray(s['cell'])*step))<minimum_distance for s in selected):continue
        selected.append(row)
        if len(selected)==count:return selected
    raise ValueError('not enough quality-surveyed, separated safe anchors')


def connected_territories(mask,starts,origin,step):
    """Multi-source graph Voronoi: every assigned cell connects to its actor seed."""
    mask=np.asarray(mask,bool);owner=np.full(mask.shape,-1,np.int16);queue=deque();actors=list(starts)
    for i,actor in enumerate(actors):
        p=tuple(np.rint((np.asarray(starts[actor][:2])-origin)/step).astype(int))
        if not mask[p] or owner[p]>=0:raise ValueError('invalid or duplicate coverage seed')
        owner[p]=i;queue.append(p)
    width,height=mask.shape
    while queue:
        x,y=queue.popleft();label=owner[x,y]
        for xx,yy in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
            if 0<=xx<width and 0<=yy<height and mask[xx,yy] and owner[xx,yy]<0:
                owner[xx,yy]=label;queue.append((xx,yy))
    return {a:owner==i for i,a in enumerate(actors)},owner>=0


def balanced_air_regions(mask,starts,origin,step):
    """Equal-area sweep strips; launch positions affect assignment, not sector size."""
    cells=np.argwhere(mask);axis=int(np.argmax(np.ptp(cells,axis=0)));counts=np.bincount(cells[:,axis],minlength=mask.shape[axis])
    cuts=[0]+[int(np.searchsorted(np.cumsum(counts),len(cells)*i/len(starts))) for i in range(1,len(starts))]+[mask.shape[axis]]
    regions=[];centers=[]
    for first,last in zip(cuts,cuts[1:]):
        region=np.zeros_like(mask);sl=[slice(None),slice(None)];sl[axis]=slice(first,last);region[tuple(sl)]=mask[tuple(sl)]
        if ndimage.label(region)[1]!=1:raise ValueError('air strips disconnected; another flight-plane topology is required')
        regions.append(region);centers.append(np.asarray(origin)+np.argwhere(region).mean(axis=0)*step)
    actors=list(starts);distance=np.linalg.norm(np.array([starts[a][:2] for a in actors])[:,None]-np.array(centers)[None],axis=2)
    assignment=linear_sum_assignment(distance)
    return {actors[i]:regions[j] for i,j in zip(*assignment)}


def coverage_route(mask,start,origin,step,radius):
    """Choose sweep targets, then fill every remaining nominal-footprint gap."""
    mask=np.asarray(mask,bool);origin=np.asarray(origin);cells=np.argwhere(mask)
    if not len(cells) or ndimage.label(mask)[1]!=1:raise ValueError('coverage region must be connected')
    radii=np.broadcast_to(radius,mask.shape)[tuple(cells.T)].astype(float)
    if not np.isfinite(radii).all() or radii.min()<step:raise ValueError('coverage radius smaller than grid step')
    pitch=max(1,int(np.median(radii)*np.sqrt(2)/step));lo=cells.min(axis=0);hi=cells.max(axis=0);chosen=[]
    for x in range(lo[0],hi[0]+1,pitch):
        for y in range(lo[1],hi[1]+1,pitch):
            block=np.argwhere(mask[x:x+pitch,y:y+pitch])+[x,y]
            if not len(block):continue
            center=np.array([x,y])+(pitch-1)/2
            chosen.append(block[np.argmin(np.linalg.norm(block-center,axis=1))])
    targets=np.asarray(chosen);nearest=cKDTree(targets*step).query(cells*step)[0]
    # The initial sweep may miss narrow edges or cells with a smaller footprint.
    while np.max(nearest/radii)>1+1e-8:
        p=cells[int(np.argmax(nearest/radii))];chosen.append(p)
        nearest=np.minimum(nearest,np.linalg.norm((cells-p)*step,axis=1))
    targets=np.asarray(chosen);order=sorted(range(len(targets)),key=lambda i:(targets[i,0]//pitch,targets[i,1] if targets[i,0]//pitch%2==0 else -targets[i,1]))
    xy=origin+targets*step;first=min(range(len(order)),key=lambda j:np.linalg.norm(xy[order[j]]-start[:2]));order=order[first:]+order[:first]
    # A short initial leg makes the deployed fleet observable before long sweeps.
    distance=np.linalg.norm(origin+cells*step-np.asarray(start[:2]),axis=1)
    short=np.flatnonzero((distance>=max(2.,2*step))&(distance<=max(4.,4*step)))
    prefix=[(origin+cells[short[np.argmin(distance[short])]]*step).tolist()] if len(short) else []
    route=prefix+[xy[i].tolist() for i in order if np.linalg.norm(xy[i]-start[:2])>.2]
    if not route:route=[list(start[:2])]
    return route,{'cells':len(cells),'planned_fraction':float(np.mean(nearest<=radii+1e-6)),'waypoints':len(route),'nominal_footprint_only':True}


class CoverageProgress:
    """Counts visited nominal camera/range footprints, not image-recognition success."""
    def __init__(self,cfg):
        self.enabled=bool(cfg.get('coverage_grid'));self.last={};self.counts={'ground':0,'aerial':0}
        if not self.enabled:return
        with np.load(cfg['coverage_grid']) as d:
            self.origin=d['origin'].copy();self.step=float(d['step'])
            self.masks={k:d['coverage_'+k+'_mask'].copy() for k in self.counts}
            self.radii={'ground':np.full(self.masks['ground'].shape,cfg.get('coverage_ground_radius',1.6)),
                        'aerial':d['coverage_aerial_radius'].copy()}
        self.covered={k:np.zeros_like(m) for k,m in self.masks.items()};self.totals={k:int(m.sum()) for k,m in self.masks.items()}
        self.maximum={k:float(self.radii[k][m].max()) if m.any() else 0. for k,m in self.masks.items()}

    def update(self,states,force=False):
        if not self.enabled:return
        for actor,state in states.items():
            xy=np.asarray(state['position'][:2]);kind=state['kind']
            if kind not in self.masks or not np.isfinite(xy).all():continue
            if not force and actor in self.last and np.linalg.norm(xy-self.last[actor])<self.step*.5:continue
            self.last[actor]=xy.copy();radius=self.maximum[kind];shape=self.masks[kind].shape
            lo=np.maximum(0,np.floor((xy-radius-self.origin)/self.step).astype(int));hi=np.minimum(shape,np.ceil((xy+radius-self.origin)/self.step).astype(int)+1)
            if np.any(hi<=lo):continue
            sl=(slice(lo[0],hi[0]),slice(lo[1],hi[1]));x,y=np.ogrid[lo[0]:hi[0],lo[1]:hi[1]]
            distance=np.hypot(self.origin[0]+x*self.step-xy[0],self.origin[1]+y*self.step-xy[1])
            observed=self.masks[kind][sl]&(distance<=self.radii[kind][sl])
            new=observed&~self.covered[kind][sl];self.counts[kind]+=int(new.sum());self.covered[kind][sl]|=observed

    def snapshot(self):
        if not self.enabled:return None
        return {k:{'covered_cells':self.counts[k],'eligible_cells':self.totals[k],
                   'fraction':self.counts[k]/self.totals[k] if self.totals[k] else 0.,
                   'covered_area_m2':self.counts[k]*self.step**2,'eligible_area_m2':self.totals[k]*self.step**2,
                   'source':'measured robot poses + nominal footprint; occlusion and image recognition not verified'} for k in self.counts}
