"""Bounded camera geometry, independent of physics and Agent actions."""
import math


class OrbitCamera:
    def __init__(self,eye,target):
        self.initial=(list(eye),list(target));self._set(eye,target)

    def _set(self,eye,target):
        self.target=list(target);d=[a-b for a,b in zip(eye,target)];self.distance=math.sqrt(sum(v*v for v in d))
        self.yaw=math.atan2(d[1],d[0]);self.pitch=math.asin(d[2]/self.distance)

    def pose(self):
        cp=math.cos(self.pitch)
        return {'eye':[self.target[0]+self.distance*cp*math.cos(self.yaw),self.target[1]+self.distance*cp*math.sin(self.yaw),self.target[2]+self.distance*math.sin(self.pitch)],'target':list(self.target),'resolution':[1920,1080]}

    def update(self,body):
        if not isinstance(body,dict) or set(body)-{'reset','zoom','orbit','pan','focus','distance'}:raise ValueError('invalid camera command')
        def vector(name,n):
            v=body[name]
            if not isinstance(v,list) or len(v)!=n or any(type(x) not in (int,float) or not math.isfinite(x) for x in v):raise ValueError('invalid camera vector')
            return v
        for name,n in [('orbit',2),('pan',2),('focus',3)]:
            if name in body:vector(name,n)
        for name in ('zoom','distance'):
            if name in body and (type(body[name]) not in (int,float) or not math.isfinite(body[name]) or body[name]<=0):raise ValueError('invalid camera distance')
        if 'reset' in body and type(body['reset']) is not bool:raise ValueError('invalid camera reset')
        if body.get('reset'):self._set(*self.initial)
        if 'focus' in body:self.target=list(body['focus'])
        if 'orbit' in body:
            x,y=body['orbit'];self.yaw+=max(-math.pi,min(math.pi,x));self.pitch=max(-1.45,min(1.55,self.pitch+y))
        if 'zoom' in body:self.distance*=max(.25,min(4.,body['zoom']))
        if 'distance' in body:self.distance=body['distance']
        self.distance=max(.5,min(5000.,self.distance))
        if 'pan' in body:
            x,y=[max(-1.,min(1.,v))*self.distance for v in body['pan']]
            right=[-math.sin(self.yaw),math.cos(self.yaw),0]
            up=[-math.sin(self.pitch)*math.cos(self.yaw),-math.sin(self.pitch)*math.sin(self.yaw),math.cos(self.pitch)]
            self.target=[p+x*r+y*u for p,r,u in zip(self.target,right,up)]
        return self.pose()
