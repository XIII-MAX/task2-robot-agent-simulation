"""Pure coordinate and USD-camera math; quaternions are scalar-first."""
import numpy as np

SOURCE_TO_WORLD = np.array([[1.,0.,0.],[0.,0.,1.],[0.,-1.,0.]])


def source_to_world(points):
    points=np.asarray(points,dtype=float)
    if points.shape[-1:] != (3,) or not np.isfinite(points).all(): raise ValueError('invalid source points')
    return points @ SOURCE_TO_WORLD.T


def quaternion_matrix(q):
    q=np.asarray(q,dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q)<1e-10:
        raise ValueError('invalid quaternion')
    w,x,y,z=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def matrix_quaternion(r):
    # Eigenvector formulation remains stable near 180-degree rotations.
    r=np.asarray(r,dtype=float)
    k=np.array([[r[0,0]-r[1,1]-r[2,2],r[1,0]+r[0,1],r[2,0]+r[0,2],r[2,1]-r[1,2]],
                [r[1,0]+r[0,1],r[1,1]-r[0,0]-r[2,2],r[2,1]+r[1,2],r[0,2]-r[2,0]],
                [r[2,0]+r[0,2],r[2,1]+r[1,2],r[2,2]-r[0,0]-r[1,1],r[1,0]-r[0,1]],
                [r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1],r.trace()]])/3
    _,vectors=np.linalg.eigh(k)
    q=vectors[:, -1][[3,0,1,2]]
    return q if q[0]>=0 else -q


def camera_quaternion(eye,target,up=(0,0,1)):
    eye,target,up=map(lambda x:np.asarray(x,dtype=float),(eye,target,up))
    if any(x.shape!=(3,) or not np.isfinite(x).all() for x in (eye,target,up)) or np.linalg.norm(up)<1e-8:
        raise ValueError('invalid camera vectors')
    forward=target-eye
    if not np.isfinite(forward).all() or np.linalg.norm(forward)<1e-8: raise ValueError('camera target equals eye')
    forward/=np.linalg.norm(forward)
    up=up/np.linalg.norm(up)
    if np.linalg.norm(np.cross(forward,up))<1e-6:up=np.eye(3)[np.argmin(np.abs(forward))]
    right=np.cross(forward,up);right/=np.linalg.norm(right)
    true_up=np.cross(right,forward)
    return matrix_quaternion(np.column_stack([right,true_up,-forward]))


def yaw_from_quaternion(q):
    r=quaternion_matrix(q)
    return float(np.arctan2(r[1,0],r[0,0]))
