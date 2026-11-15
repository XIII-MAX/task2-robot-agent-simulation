"""Distributed starts and bounded patrol routes on verified geometry."""
import numpy as np
from scipy import ndimage
from .scene_automation import SurfaceMap


def spread_cells(mask,origin,step,count,minimum_distance=2.):
    labels,_=ndimage.label(mask);sizes=np.bincount(labels.ravel());sizes[0]=0
    useful=mask&(sizes[labels]>=max(25,int(4/step**2)))
    cells=np.argwhere(useful);cells=cells[::max(1,int(np.ceil(len(cells)/12000)))]
    if len(cells)<count:raise ValueError('not enough supported distributed spawn cells')
    xy=np.asarray(origin)+cells*step;center=np.mean(xy,axis=0)
    selected=[int(np.argmin(np.linalg.norm(xy-center,axis=1)))];dist=np.linalg.norm(xy-xy[selected[0]],axis=1)
    for _ in range(count-1):
        best=int(np.argmax(dist))
        if dist[best]<minimum_distance:raise ValueError('insufficient robot spawn separation')
        selected.append(best);dist=np.minimum(dist,np.linalg.norm(xy-xy[best],axis=1))
    return cells[selected]


def paired_spawn_cells(height,safe,aerial_safe,origin,step,pairs=5):
    """Choose globally separated shared XY anchors, with tracking room on land."""
    if type(pairs) is not int or pairs<1:raise ValueError('positive pair count required')
    safe=np.asarray(safe,bool)&np.isfinite(height)&np.asarray(aerial_safe,bool)
    # Padding matters when a supported component touches the atlas boundary.
    clearance=ndimage.distance_transform_edt(np.pad(safe,1))[1:-1,1:-1]*step
    tracking=safe&(clearance>=max(.6,1.5*step))
    cells=np.argwhere(tracking)
    if not len(cells):raise ValueError('no supported paired deployment territory')
    span=np.ptp(cells,axis=0)*step
    return spread_cells(tracking,origin,step,pairs,minimum_distance=max(3.,float(np.linalg.norm(span))*.12)),tracking


def plan_patrol(starts,height,ground_safe,aerial_safe,air_top,origin,step,max_points=4):
    routes={};lengths={};masks={};assigned=np.zeros_like(ground_safe);origin=np.asarray(origin)
    for prefix,mask,kind in (('G',ground_safe,'ground'),('U',aerial_safe,'aerial')):
        actors=[a for a in starts if a.startswith(prefix)]
        if not actors:continue
        free=np.argwhere(mask);xy=origin+free*step
        distances=np.linalg.norm(xy[:,None,:]-np.array([starts[a][:2] for a in actors])[None,:,:],axis=2)
        owners=np.argmin(distances,axis=1)
        for owner,actor in enumerate(actors):
            margin=1.2 if kind=='ground' else 2.
            others=np.delete(distances,owner,axis=1)
            core=(owners==owner)&((others.min(axis=1)-distances[:,owner]>=margin) if others.shape[1] else True)
            owned=np.zeros_like(mask);owned[tuple(free[core].T)]=True
            labels,_=ndimage.label(owned);cell=tuple(np.rint((np.array(starts[actor][:2])-origin)/step).astype(int));label=labels[cell]
            region=owned&(labels==label) if label else np.zeros_like(mask)
            if not region.any():raise ValueError('spawn has no connected patrol territory: '+actor)
            masks[actor]=region
            if kind=='ground':assigned|=region
            nav=SurfaceMap(height,region,origin,step,aerial_safe=region,surface_top=air_top)
            candidates=np.argwhere(region);candidates=candidates[::max(1,int(np.ceil(len(candidates)/2500)))]
            points=origin+candidates*step;chosen=[];nearest=np.linalg.norm(points-np.array(starts[actor][:2]),axis=1)
            for _ in range(max_points):
                i=int(np.argmax(nearest))
                if nearest[i]<max(1.,step*2):break
                chosen.append(i);nearest=np.minimum(nearest,np.linalg.norm(points-points[i],axis=1))
            # Visit the sampled territory in nearest-neighbour order.
            current=np.array(starts[actor][:2]);pending=chosen.copy();route=[];length=0.
            while pending:
                i=min(pending,key=lambda j:np.linalg.norm(points[j]-current));pending.remove(i);goal=points[i]
                path=nav.plan(current,goal,kind)
                length+=sum(np.linalg.norm(np.array(b[:2])-a[:2]) for a,b in zip(path,path[1:]))
                route.append(goal.tolist() if kind=='ground' else goal.tolist()+[float(starts[actor][2])]);current=goal
            if not route:route=[list(starts[actor][:2]) if kind=='ground' else list(starts[actor])]
            routes[actor]=route;lengths[actor]=float(length)
    return routes,lengths,assigned,masks


class PatrolProgress:
    def __init__(self,cfg):
        from .coverage import CoverageProgress
        self.coverage=CoverageProgress(cfg)
        self.routes={a:[list(p) for p in cfg.get('patrol_routes',{}).get(a,[cfg['sectors'][a]])] for a in cfg['starts']}
        self.indices={a:0 for a in self.routes}
    def goal(self,actor):return self.routes[actor][min(self.indices[actor],len(self.routes[actor])-1)]
    def update(self,states):
        self.coverage.update(states)
        reached=[]
        for actor,state in states.items():
            i=self.indices[actor]
            if i>=len(self.routes[actor]):continue
            goal=self.routes[actor][i];dimensions=3 if state['kind']=='aerial' else 2
            if np.linalg.norm(np.array(state['position'][:dimensions])-goal[:dimensions])<.2:
                self.coverage.update({actor:state},force=True)
                self.indices[actor]+=1;reached.append(actor)
        return reached
    def done(self,actor):return self.indices[actor]>=len(self.routes[actor])
    def snapshot(self):
        actors={a:{'visited':i,'total':len(self.routes[a]),'next_waypoint':None if self.done(a) else self.goal(a)} for a,i in self.indices.items()}
        return {'visited':sum(self.indices.values()),'total':sum(len(r) for r in self.routes.values()),'actors':actors,'coverage':self.coverage.snapshot(),
                'complete':all(self.done(a) for a in self.routes)}
