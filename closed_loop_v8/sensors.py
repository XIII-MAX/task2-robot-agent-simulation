"""Actual PhysX range scans. Gaussian radiance is not collider geometry."""
import numpy as np
from .geometry import quaternion_matrix


def lidar_scan(state,raycast,sim_time,beams=180,max_range=40.):
    if not 36<=beams<=720 or not 1<=max_range<=100:raise ValueError('invalid LiDAR configuration')
    rotation=quaternion_matrix(state['orientation']);mount=np.array([0.,0.,.46 if state['kind']=='ground' else .045])
    origin=np.asarray(state['position'])+rotation@mount
    angles=np.linspace(-np.pi,np.pi,beams,endpoint=False);ranges=[];points=[];hits=[]
    elevations=[-45.,-15.,0.] if state['kind']=='aerial' else [0.]
    ray_angles=[(angle,np.deg2rad(elevation)) for elevation in elevations for angle in angles]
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
        'elevations_deg':elevations,'beams_per_ring':beams,
        'angle_increment_rad':float(2*np.pi/beams),'ranges_m':ranges,'points_world_m':points,'hit_paths':hits,
        'sensor_origin_world_m':origin.tolist(),'sensor_orientation_wxyz':state['orientation'],
        'valid_hits':sum(v is not None for v in ranges),'source':'actual PhysX collider ray queries; not Gaussian radiance or millimetre-wave radar'}
