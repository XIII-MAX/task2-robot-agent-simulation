"""Native dynamic target and continuous supported motion for joint tasks."""
import math
import numpy as np
from .isaac_adapter import IsaacAdapter
from .geometry import camera_quaternion,quaternion_matrix

def nadir_visible(eye,target,focal_mm,resolution=(960,540)):
    depth=eye[2]-target[2]
    if depth<=0:return False
    half=depth*20.955/(2*focal_mm)
    return abs(target[0]-eye[0])<=half and abs(target[1]-eye[1])<=half*resolution[1]/resolution[0]

def precise_endpoint(nav,xy):
    if len(xy)!=2 or not np.isfinite(xy).all() or not nav.is_safe(xy):raise ValueError('unsupported precise endpoint')
    return [float(xy[0]),float(xy[1]),nav.z(xy)]

class CooperationAdapter(IsaacAdapter):
    native_physics=True
    def __init__(self,scenario,output):
        self.cooperation_time=-1.;self._target_ready=False;self.observer_camera=None;self.observer_actor=None
        self.target_audit={'runtime_pose_writes':0,'force_steps':0,'distance_m':0.,'maximum_speed_mps':0.,'support_violations':0}
        self._previous_target=None;self._heading=.3;self._move_requests={};self._visibility_state=False
        super().__init__(scenario,output)
        from pxr import UsdPhysics,UsdShade,PhysxSchema,UsdGeom
        self.target_body=self.dynamic_objects['T1'];self.target_path='/World/Dynamic/T1'
        material=UsdShade.Material.Define(self.stage,'/World/PhysicsMaterials/CooperativeLoad')
        physics=UsdPhysics.MaterialAPI.Apply(material.GetPrim());physics.CreateStaticFrictionAttr(0.);physics.CreateDynamicFrictionAttr(0.);physics.CreateRestitutionAttr(0.)
        PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr('multiply')
        UsdShade.MaterialBindingAPI.Apply(self.stage.GetPrimAtPath(self.target_path)).Bind(material,materialPurpose='physics')
        rigid=PhysxSchema.PhysxRigidBodyAPI.Apply(self.stage.GetPrimAtPath(self.target_path))
        rigid.CreateSleepThresholdAttr(0.);rigid.CreateStabilizationThresholdAttr(0.)
        # The base constructor has already cooked contacts. Recreate physics
        # once during construction so the target's new material is consumed.
        self.world.reset();self.frame=0
        for actor,robot in self.robots.items():
            if self.kinds[actor]=='ground':
                damping=np.zeros(robot.num_dof);damping[self.wheels[actor]]=120.
                robot.get_articulation_controller().set_gains(kps=np.zeros(robot.num_dof),kds=damping)
        from isaacsim.sensors.camera import Camera
        self.observer_camera=Camera('/World/Cameras/CooperationObserver',resolution=(960,540));self.observer_camera.initialize()
        self.observer_camera.set_focal_length(float(scenario.get('aerial_camera_focal_mm',600.))/10);self.observer_camera.set_clipping_range(.02,5000.)
        self.observer_actor=next(a for a in self.robots if a.startswith('U'));self._target_ready=True
        UsdGeom.Imageable(self.stage.GetPrimAtPath(self.target_path)).MakeInvisible()
        self._update_cameras()
        for _ in range(8):self.world.render()

    def target_state(self):
        p,q=self.target_body.get_world_poses();v=self.target_body.get_linear_velocities()
        return {'id':'T1','position':np.asarray(p[0]).tolist(),'orientation':np.asarray(q[0]).tolist(),'velocity':np.asarray(v[0]).tolist(),'sim_time':self.cooperation_time,'source':'native_physx_dynamic_body'}
    def _control(self):
        super()._control()
        if not self._target_ready:return
        from pxr import UsdGeom
        active=self.cooperation_time>=self.scenario['cooperation'].get('activate_at',4.)
        if active!=self._visibility_state:
            visible=UsdGeom.Imageable(self.stage.GetPrimAtPath(self.target_path));visible.MakeVisible() if active else visible.MakeInvisible();self._visibility_state=active
        state=self.target_state();p=np.array(state['position']);v=np.array(state['velocity']);center=np.array(self.scenario['cooperation']['arena']['center']);radial=p[:2]-center;radius=float(np.linalg.norm(radial))
        if active:
            if radius>.95:self._heading=math.atan2(-radial[1],-radial[0])+.25
            desired=.15*np.array([math.cos(self._heading),math.sin(self._heading)])
        else:desired=np.zeros(2)
        force=np.r_[np.clip(32*(desired-v[:2]),-8.,8.),0.]
        z=quaternion_matrix(state['orientation'])[:,2];omega=np.asarray(self.target_body.get_angular_velocities()[0]);torque=np.clip(.8*np.cross(z,[0,0,1])-.12*omega,-.3,.3)
        self.target_body.apply_forces_and_torques_at_pos(forces=force.astype('float32')[None],torques=torque.astype('float32')[None],is_global=True)
        self.target_audit['force_steps']+=1

    def _update_cameras(self):
        super()._update_cameras()
        if self.observer_camera is not None and self.observer_actor:
            p=np.array(self.state(self.observer_actor)['position']);eye=p+[0,0,-.045];target=eye+[0,0,-10]
            self.observer_camera.set_world_pose(position=eye,orientation=camera_quaternion(eye,target),camera_axes='usd')

    def tick(self,render=True):
        super().tick(render)
        if not self._target_ready:return
        state=self.target_state();p=state['position'];speed=float(np.linalg.norm(state['velocity'][:2]));self.target_audit['maximum_speed_mps']=max(self.target_audit['maximum_speed_mps'],speed)
        if self._previous_target is not None:self.target_audit['distance_m']+=float(np.linalg.norm(np.array(p[:2])-self._previous_target))
        self._previous_target=np.array(p[:2]);center=self.scenario['cooperation']['arena']['center']
        if not self.surface_map.is_safe(p[:2]) or math.dist(p[:2],center)>1.7:
            self.target_audit['support_violations']+=1;raise RuntimeError('dynamic target escaped supported experiment patch')

    def observe_target(self,actor,now):
        if now<self.scenario['cooperation'].get('activate_at',4.) or self.kinds[actor]!='aerial':return None
        from omni.physx import get_physx_scene_query_interface
        state=self.target_state();eye=np.array(self.state(actor)['position'])+[0,0,-.045];target=np.array(state['position'])
        if not nadir_visible(eye,target,float(self.scenario.get('aerial_camera_focal_mm',600.))):return None
        direction=target-eye;distance=float(np.linalg.norm(direction));hit=get_physx_scene_query_interface().raycast_closest(tuple(map(float,eye)),tuple(map(float,direction/distance)),distance+.5)
        path=str(hit.get('rigidBody','') or hit.get('collision',''))
        if not hit.get('hit') or not path.startswith(self.target_path):return None
        return {'id':'T1','position':state['position'],'velocity':state['velocity'],'sim_time':now,'observer':actor,'ray_hit_path':path,'source':'native camera frustum + PhysX LOS + simulated semantic label; not VLM recognition'}

    def move_exact(self,actor,target):
        target=list(target);old=self._move_requests.get(actor)
        if old is not None and np.linalg.norm(np.array(old)-target)<.025:return
        if self.kinds[actor]=='ground':
            endpoint=precise_endpoint(self.surface_map,target)
            super().move(actor,target)
            exact=np.array([endpoint[0],endpoint[1],endpoint[2]+.250943615])
            if self.paths[actor]:self.paths[actor].append(exact)
            elif np.linalg.norm(self.targets[actor][:2]-exact[:2])>.001:self.paths[actor].append(exact)
            else:self.targets[actor]=exact
        else:super().move(actor,target)
        self._move_requests[actor]=target

    def stop(self,actor):super().stop(actor);self._move_requests.pop(actor,None)
    def observer_rgb(self):
        rgba=np.asarray(self.observer_camera.get_rgba())
        if rgba.ndim!=3:raise RuntimeError('native tracker image unavailable')
        return rgba[:,:,:3].astype(np.uint8)
    def reset_episode(self):
        self.cooperation_time=-1.;self._target_ready=False;super().reset_episode();self._target_ready=True
        self._previous_target=None;self._move_requests={};self._heading=.3
        self.target_audit.update(runtime_pose_writes=0,force_steps=0,distance_m=0.,maximum_speed_mps=0.,support_violations=0)
