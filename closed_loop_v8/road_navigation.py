"""Static-map costs and supported route simplification for long road missions."""
import math
from collections import OrderedDict
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from .scene_automation import NavigationError


def supported_cruise_speed(nav, position, waypoint, bottom_offset, cruise):
    """Slow wheel motion before a road drop or reduced support margin."""
    dx = float(waypoint[0] - position[0])
    dy = float(waypoint[1] - position[1])
    distance = math.hypot(dx, dy)
    if distance < .04:
        return cruise
    here = nav.z(position[:2], reference=True)
    clearance = position[2] - bottom_offset - here
    if clearance > .065 or clearance < -.045:
        return min(cruise, .18)
    lookahead = min(distance, .85)
    ahead = (position[0] + dx * lookahead / distance, position[1] + dy * lookahead / distance)
    try:
        drop = here - nav.z(ahead, reference=True)
    except ValueError:
        return min(cruise, .25)
    return min(cruise, .52) if drop > .05 * lookahead else cruise


def tracking_safe_mask(mask,step,margin=1.2):
 """Reserve lateral tracking error inside the already supported road cells."""
 from scipy.ndimage import distance_transform_edt
 if step<=0 or margin<0:raise ValueError('positive grid step and nonnegative tracking margin required')
 mask=np.asarray(mask,bool)
 distance=distance_transform_edt(np.pad(mask,1))*step
 return mask&(distance[1:-1,1:-1]>margin)


def tracking_start_anchor(nav,start,tree=None,maximum=1.2):
 """Recover small tracking drift through audited reserve, never unknown floor."""
 from scipy.spatial import cKDTree
 start=np.asarray(start[:2],float)
 if nav.is_safe(start):return start
 support=getattr(nav,'tracking_support_safe',None)
 if support is None or nav.body_clear_safe is None:raise NavigationError('unsupported_endpoint')
 def supported(points):
  cells=np.rint((points-nav.origin)/nav.step).astype(int)
  if np.any(cells<0) or np.any(cells>=nav.safe.shape):return False
  def allowed(q):return support[tuple(q.T)]&nav.body_clear_safe[tuple(q.T)]&np.isfinite(nav.height[tuple(q.T)])
  if not np.all(allowed(cells)):return False
  p,q=cells[:-1],cells[1:];diagonal=np.all(p!=q,axis=1)
  return bool(np.all(allowed(np.c_[p[diagonal,0],q[diagonal,1]])&allowed(np.c_[q[diagonal,0],p[diagonal,1]])))
 if not supported(start[None]):raise NavigationError('unsupported_endpoint')
 if tree is None:tree=cKDTree(nav.origin+np.argwhere(nav.safe)*nav.step)
 candidates=tree.query_ball_point(start,maximum)
 for index in sorted(candidates,key=lambda i:float(np.linalg.norm(tree.data[i]-start))):
  anchor=tree.data[index];distance=float(np.linalg.norm(anchor-start))
  points=np.linspace(start,anchor,max(2,int(math.ceil(distance/min(.1,nav.step/3)))+1))
  if nav.is_safe(anchor) and supported(points):return anchor.copy()
 raise NavigationError('no_supported_tracking_recovery')


class RoadDistance:
 """Map-only cached costs; contains neither target truth nor role allocation."""
 def __init__(self,nav,cache_size=32):
  self.nav=nav;self.limit=cache_size;self.fields=OrderedDict();cells=np.argwhere(nav.safe);n=len(cells)
  self.ids=np.full(nav.safe.shape,-1,np.int32);self.ids[nav.safe]=np.arange(n);rows=[];cols=[];weights=[]
  for dx,dy in [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]:
   q=cells+[dx,dy];valid=np.all((q>=0)&(q<nav.safe.shape),axis=1);select=np.flatnonzero(valid);p=cells[select];q=q[select]
   valid=nav.safe[tuple(q.T)]
   if dx and dy:valid &= nav.safe[p[:,0]+dx,p[:,1]]&nav.safe[p[:,0],p[:,1]+dy]
   p,q=p[valid],q[valid];rows.append(self.ids[tuple(p.T)]);cols.append(self.ids[tuple(q.T)]);weights.append(np.full(len(p),nav.step*math.hypot(dx,dy))+abs(nav.height[tuple(p.T)]-nav.height[tuple(q.T)]))
  self.graph=coo_matrix((np.concatenate(weights),(np.concatenate(rows),np.concatenate(cols))),shape=(n,n)).tocsr()
  from scipy.spatial import cKDTree
  self.tracking_tree=cKDTree(nav.origin+cells*nav.step)
 def index(self,point):
  cell=self.nav.cell(point)
  if any(cell[k]<0 or cell[k]>=self.ids.shape[k] for k in (0,1)) or self.ids[cell]<0:raise NavigationError('unsupported_endpoint')
  return int(self.ids[cell])
 def __call__(self,start,goal):
  b=self.index(goal);anchor=tracking_start_anchor(self.nav,start,self.tracking_tree);a=self.index(anchor)
  if b not in self.fields:
   self.fields[b]=dijkstra(self.graph,indices=b,directed=True)
   if len(self.fields)>self.limit:self.fields.popitem(last=False)
  else:self.fields.move_to_end(b)
  cost=float(self.fields[b][a])
  if not math.isfinite(cost):raise NavigationError('no_supported_route')
  return cost+math.dist(start[:2],anchor)


def reusable_approach(start,old_target,new_target,waypoints):
 return bool(old_target is not None and len(waypoints) and math.dist(start[:2],new_target[:2])>20. and math.dist(old_target[:2],new_target[:2])<=1.)


def smooth_route(nav,route,maximum_segment=8.):
 if len(route)<2:return route
 # Collinear A* reduction can leave a single 100m segment. Reintroduce
 # feedback waypoints before string pulling so lateral error cannot grow
 # unchecked all the way to a distant endpoint on a sloped road.
 dense=[route[0]]
 for a,b in zip(route,route[1:]):
  count=max(1,int(math.ceil(math.dist(a[:2],b[:2])/maximum_segment)))
  for u in np.linspace(0.,1.,count+1)[1:]:
   xy=(1-u)*np.asarray(a[:2])+u*np.asarray(b[:2]);dense.append([float(xy[0]),float(xy[1]),nav.z(xy)])
 route=dense
 def supported(a,b):
  length=math.dist(a[:2],b[:2])
  if length>maximum_segment:return False
  p=np.linspace(np.array(a[:2]),np.array(b[:2]),max(2,int(math.ceil(length/min(.1,nav.step/3)))+1));cells=np.rint((p-nav.origin)/nav.step).astype(int)
  if np.any(cells<0) or np.any(cells>=nav.safe.shape):return False
  def allowed(q):return nav.safe[tuple(q.T)]&(True if nav.body_clear_safe is None else nav.body_clear_safe[tuple(q.T)])
  if not np.all(allowed(cells)):return False
  previous,following=cells[:-1],cells[1:];diagonal=np.all(previous!=following,axis=1)
  return bool(np.all(allowed(np.c_[previous[diagonal,0],following[diagonal,1]])&allowed(np.c_[following[diagonal,0],previous[diagonal,1]])))
 result=[route[0]];i=0
 while i<len(route)-1:
  candidate=i+1
  for j in range(i+2,len(route)):
   if math.dist(route[i][:2],route[j][:2])>maximum_segment:break
   if supported(route[i],route[j]):candidate=j
  result.append(route[candidate]);i=candidate
 return result
