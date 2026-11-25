"""Source-density quality core and safe aerial sampling, independent of target truth."""
import math
import numpy as np

def quality_tiles(index,scale,quantile=.7):
    rows=index.get('tiles',[])
    if not rows or not math.isfinite(scale) or scale<=0 or not 0<=quantile<=1:raise ValueError('invalid quality input')
    threshold=max(300.,float(np.quantile([r['point_count'] for r in rows],quantile)))
    result=[]
    for row in rows:
        if row['point_count']<threshold:continue
        x,y=np.asarray(row['origin'],float)*scale;width=float(row['width'])*scale
        if width<=0 or not np.isfinite([x,y,width]).all():raise ValueError('invalid quality tile')
        result.append({'id':row.get('tile_id',str(len(result))),'bounds':[float(x),float(x+width),float(y),float(y+width)],'qualified_sample_count':row['point_count']})
    if not result:raise ValueError('empty clear core')
    return result,threshold

def inside_core(xy,tiles):
    return any(b[0]<=xy[0]<b[1] and b[2]<=xy[1]<b[3] for b in (t['bounds'] for t in tiles))

def core_bounds(tiles):
    b=np.array([t['bounds'] for t in tiles]);return [float(b[:,0].min()),float(b[:,1].max()),float(b[:,2].min()),float(b[:,3].max())]

def core_sectors(tiles,nav,spacing,altitude):
    if spacing<=0:raise ValueError('positive spacing required')
    x0,x1,y0,y1=core_bounds(tiles);result=[]
    for x in np.arange(x0+spacing/2,x1,spacing):
        for y in np.arange(y0+spacing/2,y1,spacing):
            if inside_core([x,y],tiles) and nav.aerial_is_safe([x,y]):
                result.append({'id':'U-C'+str(len(result)+1).zfill(3),'kind':'aerial','position':[float(x),float(y),float(altitude)]})
    if not result:raise ValueError('no supported core search sector')
    return result

def core_spawns(sectors,count,avoid,minimum_distance):
    points=np.array([s['position'] for s in sectors if math.dist(s['position'][:2],avoid[:2])>=minimum_distance])
    if len(points)<count:raise ValueError('insufficient distributed air starts')
    chosen=[points[np.argmax(points[:,0])]]
    while len(chosen)<count:
        distances=np.min(np.linalg.norm(points[:,None,:2]-np.array(chosen)[None,:,:2],axis=2),axis=1);i=int(np.argmax(distances))
        if distances[i]<2.:raise ValueError('air starts not separated')
        chosen.append(points[i])
    return np.array(chosen)

def scout_view(spec,states,now):
    aerial=sorted(a for a,s in states.items() if s['kind']=='aerial')
    scouts=[a for a in spec.get('scout_actors',aerial) if a in states]
    overview=spec.get('overview_seconds',8.)
    if now<overview or not scouts:return list(spec['search_eye']),list(spec['search_target']),None
    actor=scouts[int((now-overview)/spec.get('scout_cycle_seconds',16.))%len(scouts)]
    ground=states[actor]['kind']=='ground'
    target=list(states[actor]['position']) if ground else [*states[actor]['position'][:2],0.]
    offset=np.array(spec.get('ground_scout_eye_offset',[7.,-9.,9.]) if ground else spec.get('scout_eye_offset',[65.,-85.,95.]),float)
    radial=np.array(target[:2])-spec.get('core_center',spec['search_target'][:2]);distance=float(np.linalg.norm(radial))
    if distance>1e-6:offset[:2]=radial/distance*np.linalg.norm(offset[:2])
    eye=(np.array(target)+offset).tolist()
    return eye,target,actor


def paired_patrol_view(spec, pairs, states, now):
    """Frame the active ground patrol and its paired drone's XY footprint."""
    available = [pair for pair in pairs if pair['air'] in states and pair['ground'] in states]
    overview = spec.get('overview_seconds', 5.)
    if now < overview or not available:
        return spec['search_eye'], spec['search_target'], None

    interval = spec.get('scout_cycle_seconds', 4.)
    pair = available[int((now-overview)/interval) % len(available)]
    ground = np.asarray(states[pair['ground']]['position'], dtype=float)
    aerial_xy = np.asarray(states[pair['air']]['position'][:2], dtype=float)
    delta = aerial_xy-ground[:2]
    separation = float(np.linalg.norm(delta))
    target = ground.copy()
    target[:2] += delta*(.42*min(1.,45./max(separation,1.)))
    base_altitude = spec.get('patrol_pair_altitude', 78.)
    altitude = base_altitude+.35*min(separation,45.)
    eye = target + [-10.*base_altitude/78.,-19.*base_altitude/78.,altitude]
    return eye.tolist(), target.tolist(), pair
