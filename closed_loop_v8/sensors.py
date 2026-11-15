"""Actual PhysX range scans. Gaussian radiance is not collider geometry."""
import numpy as np
from .geometry import quaternion_matrix


def sensor_camera_pose(state,mode,nadir=False,ground_mount=None):
    p=np.asarray(state['position']);rotation=quaternion_matrix(state['orientation']);ground=state['kind']=='ground'
    if mode=='onboard':
        eye=p+rotation@np.array((ground_mount or [.18,0,.43]) if ground else [.065,0,-.035 if nadir else .035])
        direction=[1.,0.,-.12] if ground else ([0.,0.,-1.] if nadir else [1.,0.,-.6])
        target=eye+rotation@np.array(direction)
    elif mode=='follow':
        eye=p+np.array([-1.2,-1.4,1.5] if ground else [.4,-.5,.25]);target=p+[0,0,.15 if ground else 0.]
    else:raise ValueError('unknown camera mode')
    return eye,target


def lidar_scan(state,raycast,sim_time,beams=180,max_range=40.,nadir=False):
    if not 36<=beams<=720 or not 1<=max_range<=1000:raise ValueError('invalid LiDAR configuration')
    rotation=quaternion_matrix(state['orientation']);mount=np.array([0.,0.,.46 if state['kind']=='ground' else (-.045 if nadir else .045)])
    origin=np.asarray(state['position'])+rotation@mount
    angles=np.linspace(-np.pi,np.pi,beams,endpoint=False);ranges=[];points=[];hits=[]
    elevations=[-45.,-15.,0.] if state['kind']=='aerial' else [0.]
    ray_angles=[(angle,np.deg2rad(elevation)) for elevation in elevations for angle in angles]
    ring_counts=[beams]*len(elevations)
    if nadir and state['kind']=='aerial':ray_angles.append((0.,-np.pi/2));elevations.append(-90.);ring_counts.append(1)
    for angle,elevation in ray_angles:
        direction=rotation@np.array([np.cos(angle)*np.cos(elevation),np.sin(angle)*np.cos(elevation),np.sin(elevation)])
        hit=raycast(origin.tolist(),direction.tolist(),float(max_range))
        valid=bool(hit.get('hit')) and not str(hit.get('collision',hit.get('rigidBody',''))).startswith('/World/Robots/'+state['id']+'/')
        distance=float(hit['distance']) if valid else None
        if distance is not None and not .04<=distance<=max_range:distance=None
        ranges.append(distance)
        points.append((origin+direction*distance).tolist() if distance is not None else None)
        hits.append(str(hit.get('collision',hit.get('rigidBody',''))) if distance is not None else None)
    return {'type':'physx_lidar','actor':state['id'],'sim_time':sim_time,'range_max_m':max_range,'angle_min_rad':-float(np.pi),
        'elevations_deg':elevations,'beams_per_ring':beams,'ring_beam_counts':ring_counts,
        'azimuths_rad':[float(a) for a,e in ray_angles],'elevations_rad':[float(e) for a,e in ray_angles],
        'angle_increment_rad':float(2*np.pi/beams),'ranges_m':ranges,'points_world_m':points,'hit_paths':hits,
        'sensor_origin_world_m':origin.tolist(),'sensor_orientation_wxyz':state['orientation'],
        'valid_hits':sum(v is not None for v in ranges),'source':'actual PhysX collider ray queries; not Gaussian radiance or millimetre-wave radar'}
