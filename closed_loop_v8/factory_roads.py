"""Explicit visual-road proxies and fail-closed distributed scene preparation.

Corridors are scene modelling inputs, not measured or automatically segmented
roads. Heights are estimated from source observations; no scale is invented.
"""
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree


def replacement_margin(cfg):
 value=float(cfg.get('ground_replacement_margin_m',.08))
 if not np.isfinite(value) or value<0 or value>1.2:raise ValueError('invalid modeled road replacement band')
 if value>.08 and cfg.get('terrain_representation')!='inferred_visual_road_proxy':raise ValueError('cleared road band requires explicit inferred simulation proxy')
 return value


def bounded_road_heights(height,mask,step,maximum_grade=.08):
 """Grade-bounded modeled heights on existing road edges; no new road cells.

 Average the greatest Lipschitz minorant and least majorant. This is a proxy
 geometry operation, not a claim the input reconstruction has this grade.
 """
 from scipy.sparse import coo_matrix
 from scipy.sparse.csgraph import dijkstra
 if step<=0 or maximum_grade<=0:raise ValueError('positive road grade parameters required')
 h=np.asarray(height,float);mask=np.asarray(mask,bool);n=int(mask.sum())
 if not n or not np.isfinite(h[mask]).all():raise ValueError('finite road height evidence required')
 ids=np.full(mask.shape,-1,np.int32);ids[mask]=np.arange(n);rows=[];cols=[]
 for axis in (0,1):
  left=[slice(None),slice(None)];right=[slice(None),slice(None)];left[axis]=slice(None,-1);right[axis]=slice(1,None)
  left,right=tuple(left),tuple(right);valid=mask[left]&mask[right];a=ids[left][valid];b=ids[right][valid];rows.extend([a,b]);cols.extend([b,a])
 r=np.concatenate(rows);c=np.concatenate(cols);weights=np.full(len(r),step*maximum_grade);r=np.r_[r,np.full(n,n)];c=np.r_[c,np.arange(n)]
 def envelope(values):
  base=float(values.min());w=np.r_[weights,values-base];graph=coo_matrix((w,(r,c)),shape=(n+1,n+1)).tocsr()
  return dijkstra(graph,indices=n,directed=True)[:n]+base
 values=h[mask];lower=envelope(values);upper=-envelope(-values);result=h.copy();result[mask]=(lower+upper)/2
 return result


def corridor_grid(lines,step=.4):
 if not lines or not np.isfinite(step) or step<=0:raise ValueError('road corridors and positive step required')
 points=[];widths=[]
 for line in lines:
  p=np.asarray(line['points'],float);width=float(line['width'])
  if p.ndim!=2 or p.shape[1]!=2 or len(p)<2 or not np.isfinite(p).all() or not np.isfinite(width) or width<=0:raise ValueError('invalid road corridor')
  points.extend(p);widths.append(width)
 points=np.array(points);pad=max(widths)/2+2*step;origin=np.floor((points.min(axis=0)-pad)/step)*step
 shape=np.ceil((points.max(axis=0)+pad-origin)/step).astype(int)+1
 ii,jj=np.indices(shape);xy=origin+np.stack([ii,jj],axis=-1)*step;distance=np.full(tuple(shape),np.inf);inside=np.zeros(tuple(shape),bool)
 for line in lines:
  for a,b in zip(line['points'],line['points'][1:]):
   a=np.array(a);v=np.array(b)-a
   if np.linalg.norm(v)<1e-9:raise ValueError('zero length road segment')
   u=np.clip(np.sum((xy-a)*v,axis=-1)/(v@v),0,1);d=np.linalg.norm(xy-(a+u[:,:,None]*v),axis=-1)
   distance=np.minimum(distance,d);inside |= d<=line['width']/2
 return origin,float(step),inside,distance


def road_profile(points,observations,radius=7.,max_inferred_gap=0.,allow_nonplanar_proxy=False):
 points=np.asarray(points,float);obs=np.asarray(observations,float)
 obs=obs[np.isfinite(obs).all(axis=1)]
 if not len(obs):raise ValueError('road height has no source observations')
 tree=cKDTree(obs[:,:2]);heights=[];audit=[];rng=np.random.default_rng(18)
 for position in points:
  try:
    ids=tree.query_ball_point(position,radius);p=obs[ids]
    if len(p)<20:raise ValueError('insufficient road height observations at '+str(position.tolist()))
    # Reject high roofs, machinery and low isolated floaters locally, before
    # selecting the strongest low-slope plane. This is a proxy height estimate.
    low,high=np.percentile(p[:,2],[8,60]);q=p[(p[:,2]>=low)&(p[:,2]<=high)]
    if len(q)<10:raise ValueError('insufficient robust road height evidence')
    q=q[rng.choice(len(q),min(len(q),1500),False)];d=np.c_[q[:,:2]-position,np.ones(len(q))];best=None
    for _ in range(140):
     ids=rng.choice(len(q),3,False)
     if abs(np.linalg.det(d[ids]))<.01:continue
     c=np.linalg.solve(d[ids],q[ids,2])
     if np.linalg.norm(c[:2])>.12:continue
     hit=abs(d@c-q[:,2])<.18
     if best is None or hit.sum()>best.sum():best=hit
    if best is None or best.sum()<8:raise ValueError('no local road plane at '+str(position.tolist()))
    c=np.linalg.lstsq(d[best],q[best,2],rcond=None)[0]
    if np.linalg.norm(c[:2])>.15:raise ValueError('road estimate is too steep')
    heights.append(float(c[2]));audit.append({'xy':position.tolist(),'observations':len(p),'inliers':int(best.sum()),'plane':c.tolist(),'residual_median':float(np.median(abs(d[best]@c-q[best,2])))})
  except ValueError as error:
   if allow_nonplanar_proxy and len(p)>=20:
    heights.append(float(np.percentile(p[:,2],25)));audit.append({'xy':position.tolist(),'status':'LOW_CONFIDENCE_LOCAL_HEIGHT_STATISTIC','reason':str(error),'observations':len(p),'height_percentiles':np.percentile(p[:,2],[10,25,50,90]).tolist()});continue
   if max_inferred_gap<=0:raise
   heights.append(float('nan'));audit.append({'xy':position.tolist(),'status':'MISSING_LOCAL_PLANE','reason':str(error)})
 heights=np.array(heights);known=np.flatnonzero(np.isfinite(heights));arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
 for i in np.flatnonzero(~np.isfinite(heights)):
  left=known[known<i];right=known[known>i]
  if not len(left) or not len(right):raise ValueError('proxy height cannot extrapolate missing endpoint')
  a,b=int(left[-1]),int(right[0]);gap=arc[b]-arc[a]
  if gap>max_inferred_gap:raise ValueError('proxy height gap exceeds evidence bound: '+str({'gap':float(gap),'left':points[a].tolist(),'right':points[b].tolist(),'missing':points[i].tolist()}))
  heights[i]=float(np.interp(arc[i],[arc[a],arc[b]],[heights[a],heights[b]]))
  audit[i].update(status='VISUALLY_SUPPORTED_PROXY_INTERPOLATION',anchor_indices=[a,b],anchor_distance=float(gap),observations=0)
 return np.array(heights),audit


def distributed_layout(nav,count=5,minimum_target_distance=80.,minimum_span=(400.,180.),arena_clearance=4.):
 mask=np.array(nav.safe,bool);labels,n=ndimage.label(mask);sizes=np.bincount(labels.ravel());sizes[0]=0
 if not n:raise ValueError('no connected ground')
 component=labels==int(sizes.argmax());cells=np.argwhere(component);xy=nav.origin+cells*nav.step
 if np.any(np.ptp(xy,axis=0)<minimum_span):raise ValueError('connected ground does not span the factory')
 clearance=ndimage.distance_transform_edt(component)*nav.step
 candidates=np.argwhere(component&(clearance>=arena_clearance))
 if not len(candidates):raise ValueError('no supported containment arena')
 candidates=candidates[::max(1,len(candidates)//64)];pool=xy[::max(1,len(xy)//16000)];best=None
 for cell in candidates:
  target=nav.origin+cell*nav.step;available=pool[np.linalg.norm(pool-target,axis=1)>=minimum_target_distance]
  if len(available)<count:continue
  chosen=[available[np.argmax(np.linalg.norm(available-target,axis=1))]]
  for _ in range(count-1):
   dist=np.min(np.linalg.norm(available[:,None,:]-np.array(chosen)[None,:,:],axis=2),axis=1);chosen.append(available[np.argmax(dist)])
  chosen=np.array(chosen);span=np.ptp(chosen,axis=0)
  if np.any(span<minimum_span):continue
  score=float(np.min(np.linalg.norm(chosen-target,axis=1))+.05*np.sum(span))
  if best is None or score>best[0]:best=(score,chosen,target,cell)
 if best is None:raise ValueError('cannot distribute ground robots far from target')
 _,starts,target,cell=best
 return {'starts':starts.tolist(),'target':target.tolist(),'ground_span':np.ptp(starts,axis=0).tolist(),'minimum_initial_target_distance':float(np.min(np.linalg.norm(starts-target,axis=1))),'arena_clearance':float(clearance[tuple(cell)]),'connected_cells':int(component.sum())}
