"""Feedback controllers: wheel rates and body-frame force/torque."""
import math
import numpy as np
from .geometry import quaternion_matrix


class WheelRateLimiter:
    """Bound wheel acceleration per physics step without editing body poses."""
    def __init__(self,maximum_acceleration=4.):
        if not math.isfinite(maximum_acceleration) or maximum_acceleration<=0:raise ValueError('positive wheel acceleration required')
        self.acceleration=float(maximum_acceleration);self.reset()
    def reset(self):self.previous=np.zeros(2)
    def command(self,rates,dt):
        rates=np.asarray(rates,float)
        if rates.shape!=(2,) or not np.isfinite(rates).all() or not math.isfinite(dt) or dt<=0:raise ValueError('finite wheel rates and positive physics step required')
        self.previous=self.previous+np.clip(rates-self.previous,-self.acceleration*dt,self.acceleration*dt)
        return tuple(self.previous)


class DifferentialController:
    def __init__(self,wheel_radius=.24,wheel_base=.5,max_speed=.7,tolerance=.3,allow_reverse=False):
        if min(wheel_radius,wheel_base,max_speed,tolerance)<=0:raise ValueError('positive controller parameters required')
        self.radius,self.base,self.speed,self.tolerance=wheel_radius,wheel_base,max_speed,tolerance;self.allow_reverse=allow_reverse

    def command(self,position,yaw,target):
        delta=np.asarray(target,dtype=float)[:2]-np.asarray(position,dtype=float)[:2]
        distance=float(np.linalg.norm(delta))
        if not np.isfinite(distance):raise ValueError('invalid target')
        if distance<=self.tolerance:return 0.,0.
        error=(math.atan2(delta[1],delta[0])-yaw+math.pi)%(2*math.pi)-math.pi
        direction=1.
        if self.allow_reverse and abs(error)>math.pi/2:
            direction=-1.;error=(error-math.copysign(math.pi,error)+math.pi)%(2*math.pi)-math.pi
        angular=float(np.clip(2.5*error,-1.4,1.4))
        linear=direction*min(self.speed,distance)*max(0.,math.cos(error)) if abs(error)<.7 else 0.
        return (linear-angular*self.base/2)/self.radius,(linear+angular*self.base/2)/self.radius


class FlightController:
    def __init__(self,mass=.03,max_speed=1.2):
        if mass<=0 or not np.isfinite(mass):raise ValueError('positive drone mass required')
        if max_speed<=0 or not np.isfinite(max_speed):raise ValueError('positive speed limit required')
        self.mass=mass
        self.max_speed=max_speed

    def command(self,position,orientation,velocity,angular_velocity,target):
        position,velocity,target=map(lambda x:np.asarray(x,dtype=float),(position,velocity,target))
        r=quaternion_matrix(orientation)
        delta=target-position
        desired_velocity=delta[:2]*1.2
        braking_speed=math.sqrt(2*1.1*np.linalg.norm(delta[:2]))
        desired_velocity*=min(1.,min(self.max_speed,braking_speed)/max(np.linalg.norm(desired_velocity),1e-9))
        accel=np.r_[np.clip(2.8*(desired_velocity-velocity[:2]),-1.5,1.5),np.clip(2.2*delta[2]-2.8*velocity[2],-4.,4.)]
        desired=self.mass*(accel+np.array([0.,0.,9.81]))
        z=desired/np.linalg.norm(desired)
        y=np.cross(z,[1.,0.,0.]);y/=np.linalg.norm(y)
        x=np.cross(y,z);rd=np.column_stack((x,y,z))
        skew=(rd.T@r-r.T@rd)/2
        error=np.array([skew[2,1],skew[0,2],skew[1,0]])
        omega=r.T@np.asarray(angular_velocity,dtype=float)
        torque=np.clip(-.0015*error-.00018*omega,-.002,.002)
        thrust=float(np.clip(desired@r[:,2],0,self.mass*9.81*2.5))
        return np.array([0.,0.,thrust]),torque
