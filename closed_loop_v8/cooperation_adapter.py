"""Native dynamic target and continuous supported motion for joint tasks."""
import math
import copy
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

def direct_segment_supported(nav,start,goal,maximum=2.5):
    distance=math.dist(start[:2],goal[:2])
    if distance>maximum:return False
    for p in np.linspace(np.array(start[:2]),np.array(goal[:2]),max(2,int(math.ceil(distance/.1))+1)):
        if not nav.is_safe(p) or not nav.body_is_clear(p):return False
    return True

def peer_segment_clear(start,goal,peers,clearance=1.65):
    a=np.asarray(start[:2]);delta=np.asarray(goal[:2])-a;denominator=float(delta@delta)
    for peer in peers:
        p=np.asarray(peer[:2]);u=float(np.clip((p-a)@delta/max(denominator,1e-12),0,1))
        if np.linalg.norm(p-(a+u*delta))<clearance:return False
    return True

def peer_navigation(nav,start,peers,clearance=1.65):
    result=copy.copy(nav);result.safe=nav.safe.copy()
    if nav.tracking_support_safe is not None:result.tracking_support_safe=nav.tracking_support_safe.copy()
    for p in peers:
        center=np.asarray(p[:2]);cell=np.array(nav.cell(center));span=int(math.ceil(clearance/nav.step))+1
        lo=np.maximum(0,cell-span);hi=np.minimum(nav.safe.shape,cell+span+1)
        if np.any(hi<=lo):continue
        indices=np.stack(np.meshgrid(np.arange(lo[0],hi[0]),np.arange(lo[1],hi[1]),indexing='ij'),axis=-1)
        distance=np.linalg.norm(nav.origin+indices*nav.step-center,axis=-1)
        result.safe[lo[0]:hi[0],lo[1]:hi[1]] &= distance>=clearance
        if result.tracking_support_safe is not None:result.tracking_support_safe[lo[0]:hi[0],lo[1]:hi[1]] &= distance>=clearance
    # The robot can leave its own supported current cell when already close.
    cell=nav.cell(start[:2]);result.safe[cell]=nav.safe[cell]
    return result

def approach_navigation(nav,start,peers,observed_target):
    result=peer_navigation(nav,start,peers)
    if observed_target:result=peer_navigation(result,start,[observed_target['position']],clearance=1.25)
    return result

class CooperationAdapter(IsaacAdapter):
    native_physics=True
    def __init__(self,scenario,output):
        self.cooperation_time=-1.;self._target_ready=False;self.observer_camera=None;self.observer_actor=None
        self.target_audit={'runtime_pose_writes':0,'force_steps':0,'distance_m':0.,'maximum_speed_mps':0.,'support_violations':0}
        self._previous_target=None;self._heading=.3;self._move_requests={};self._long_approach_anchors={};self._visibility_state=False;self.camera_mode='search';self.camera_estimates={};self.tracker_id=None;self.search_focal= float(scenario.get('cooperation',{}).get('exploration',{}).get('search_focal_mm',scenario.get('aerial_camera_focal_mm',600.)))
        super().__init__(scenario,output)
        self.target_body = None
        self.target_path = None
        self.visual_inspection = bool(scenario.get('vision_maintenance'))
        self.patrol_only = bool(scenario['cooperation'].get('patrol_only'))
        if not self.visual_inspection and not self.patrol_only:
            self._initialize_mobile_target()
        self.observer_camera,product=self._render_camera('/World/Cameras/CooperationObserver',(960,540))
        self.recording_products.append(product)
        self.observer_camera.initialize()
        self.observer_camera.set_focal_length(float(scenario.get('aerial_camera_focal_mm',600.))/10);self.observer_camera.set_clipping_range(.02,5000.)
        self.observer_actor=next(a for a in self.robots if a.startswith('U'))
        self._update_cameras()
        for _ in range(8):self.world.render()

    def _initialize_mobile_target(self):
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
        for limiter in self.wheel_rate_limiters.values():limiter.reset()
        for actor,robot in self.robots.items():
            if self.kinds[actor]=='ground':
                damping=np.zeros(robot.num_dof);damping[self.wheels[actor]]=120.
                robot.get_articulation_controller().set_gains(kps=np.zeros(robot.num_dof),kds=damping)
        self._audit_ground_actuators()
        self._target_ready=True
        UsdGeom.Imageable(self.stage.GetPrimAtPath(self.target_path)).MakeInvisible()

    def target_state(self):
        if self.target_body is None:
            return None
        p,q=self.target_body.get_world_poses();v=self.target_body.get_linear_velocities()
        return {'id':'T1','position':np.asarray(p[0]).tolist(),'orientation':np.asarray(q[0]).tolist(),'velocity':np.asarray(v[0]).tolist(),'sim_time':self.cooperation_time,'source':'native_physx_dynamic_body'}
    def _control(self):
        super()._control()
        maintenance = getattr(self, 'patrol_maintenance', None)
        if maintenance:
            maintenance.control(self.dt)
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
            state=self.state(self.observer_actor);p=np.array(state['position'])
            if state['kind']=='aerial':eye=p+[0,0,-.045];target=eye+[0,0,-10];focal=self.effective_focal(self.observer_actor)
            else:
                from .sensors import sensor_camera_pose
                eye,target=sensor_camera_pose(state,'onboard',ground_mount=self.scenario.get('ground_camera_mount'));focal=15.
            self.observer_camera.set_focal_length(focal/10.)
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
        if not self._target_ready:return None
        if now<self.scenario['cooperation'].get('activate_at',4.):return None
        if self.kinds[actor]!='aerial' and not self.scenario['cooperation'].get('exploration'):return None
        from omni.physx import get_physx_scene_query_interface
        state=self.target_state();robot=self.state(actor);target=np.array(state['position'])
        if self.kinds[actor]=='aerial':
            eye=np.array(robot['position'])+[0,0,-.045];focal=self.effective_focal(actor)
            if not nadir_visible(eye,target,focal):return None
        else:
            from .sensors import sensor_camera_pose
            from .exploration import perspective_visible
            eye,aim=sensor_camera_pose(robot,'onboard',ground_mount=self.scenario.get('ground_camera_mount'));focal=15.
            if not perspective_visible(eye,aim-eye,target,focal,self.scenario['cooperation']['exploration'].get('ground_detection_range',18.)):return None
        direction=target-eye;distance=float(np.linalg.norm(direction));hit=get_physx_scene_query_interface().raycast_closest(tuple(map(float,eye)),tuple(map(float,direction/distance)),distance+.5)
        path=str(hit.get('rigidBody','') or hit.get('collision',''))
        if not hit.get('hit') or not path.startswith(self.target_path):return None
        return {'id':'T1','position':state['position'],'velocity':state['velocity'],'sim_time':now,'observer':actor,'ray_hit_path':path,'focal_mm':focal,'sensor_kind':self.kinds[actor],'source':'native camera frustum + PhysX LOS + simulated semantic label; not VLM recognition'}

    def effective_focal(self,actor):
        if not self.scenario['cooperation'].get('exploration'):return float(self.scenario.get('aerial_camera_focal_mm',600.))
        estimate=self.camera_estimates.get(actor)
        if actor==self.tracker_id and estimate and math.dist(self.state(actor)['position'][:2],estimate['position'][:2])<=2.5:return float(self.scenario.get('aerial_camera_focal_mm',600.))
        return self.search_focal

    def sensor_snapshot(self,actor,sim_time,camera_mode='onboard'):
        if not self.scenario['cooperation'].get('exploration') or self.kinds[actor]!='aerial':return super().sensor_snapshot(actor,sim_time,camera_mode)
        if camera_mode!='onboard':
            old=self.scenario.get('aerial_camera_focal_mm');self.scenario['aerial_camera_focal_mm']=15.
            try:return super().sensor_snapshot(actor,sim_time,camera_mode)
            finally:self.scenario['aerial_camera_focal_mm']=old
        import base64,io
        from PIL import Image
        from .sensors import lidar_scan
        from omni.physx import get_physx_scene_query_interface
        previous=self.observer_actor;self.observer_actor=actor;self._update_cameras()
        try:
            for _ in range(3):self.world.render()
            rgb=self.observer_rgb();state=self.state(actor);eye=np.array(state['position'])+[0,0,-.045];buffer=io.BytesIO();Image.fromarray(rgb).save(buffer,format='JPEG',quality=95)
            return {'actor':actor,'sim_time':sim_time,'state':state,'camera':{'mode':camera_mode,'resolution':[960,540],'intrinsics':np.asarray(self.observer_camera.get_intrinsics_matrix()).tolist(),
                    'eye_world_m':eye.tolist(),'target_world_m':(eye+[0,0,-10]).tolist(),'source':'isaac_native_stabilized_nadir_rgb','generative_repair_applied':False,'external_observer':False,'focal_mm':self.effective_focal(actor),'image':'data:image/jpeg;base64,'+base64.b64encode(buffer.getvalue()).decode()},
                    'lidar':lidar_scan(state,get_physx_scene_query_interface().raycast_closest,sim_time,max_range=float(self.scenario.get('lidar_max_range',{}).get('aerial',40.)),nadir=True)}
        finally:self.observer_actor=previous;self._update_cameras()

    def direct_view(self,mission):
        if not self.scenario['cooperation'].get('director'):return
        maintenance = getattr(self, 'patrol_maintenance', None)
        resumed = mission.get('patrol_resumed_at')
        show_worksite = resumed is None or (self.cooperation_time-resumed)%26. < 10.
        if (maintenance and maintenance.dispatched_at is not None
                and (not maintenance.complete or (self.visual_inspection and show_worksite))):
            self.scenario['camera_eye'], self.scenario['camera_target'] = maintenance.camera_pose(self.cooperation_time)
            self.camera_mode = self.director_focus = 'maintenance'
            self.director_pair = None
            return
        pairs = self.scenario['cooperation'].get('exploration', {}).get('patrol_pairs', [])
        if (self.visual_inspection or self.patrol_only) and pairs:
            from .clear_core import paired_patrol_view
            eye,target,pair = paired_patrol_view(self.scenario['cooperation']['director'],pairs,
                                               {a:self.state(a) for a in self.robots},self.cooperation_time)
            focus = pair['ground'] if pair else None
            if focus and focus==getattr(self,'director_focus',None):
                eye = .92*np.asarray(self.scenario['camera_eye']) + .08*np.asarray(eye)
                target = .92*np.asarray(self.scenario['camera_target']) + .08*np.asarray(target)
            self.scenario['camera_eye'],self.scenario['camera_target'] = list(eye),list(target)
            self.camera_mode,self.director_focus,self.director_pair = 'search',focus,pair
            return
        phase=mission['phase'];known=mission.get('target');self.camera_mode='lock' if mission.get('proposal') else 'search'
        if known and mission.get('ground_max_distance',0.)<=12. and (mission.get('proposal') or phase in ('holding','completed','paused','reforming')):
            p=np.array(known['position']);desired_eye=p+[9.,-12.,16.];desired_target=p;self.director_focus='joint_team'
        elif self.scenario['cooperation'].get('exploration',{}).get('clear_core'):
            from .clear_core import scout_view
            desired_eye,desired_target,self.director_focus=scout_view(self.scenario['cooperation']['director'],{a:self.state(a) for a in self.robots},self.cooperation_time)
            desired_eye=np.array(desired_eye);desired_target=np.array(desired_target)
        else:
            spec=self.scenario['cooperation']['director'];desired_eye=np.array(spec['search_eye']);desired_target=np.array(spec['search_target'])
        self.scenario['camera_eye']=(.94*np.array(self.scenario['camera_eye'])+.06*desired_eye).tolist()
        self.scenario['camera_target']=(.94*np.array(self.scenario['camera_target'])+.06*desired_target).tolist()

    def camera_metadata(self):
        result=super().camera_metadata()
        result['director_focus']=getattr(self,'director_focus',None)
        if getattr(self,'director_pair',None):
            result['director_pair']=self.director_pair
        return result

    def inspect_view(self, command=None):
        command = dict(command or {})
        maintenance = getattr(self, 'patrol_maintenance', None)
        additions = maintenance.physical_states() if maintenance else {}
        if command.get('actor') in additions:
            state = additions[command.pop('actor')]
            command.update(reset=True, focus=state['position'], distance=4., orbit=[-.6, -.65])
        result = super().inspect_view(command)
        result['agents'].update(additions)
        return result

    def move_exact(self,actor,target):
        target=list(target);old=self._move_requests.get(actor)
        if old is not None and np.linalg.norm(np.array(old)-target)<.025:return True
        if self.kinds[actor]=='ground':
            endpoint=precise_endpoint(self.surface_map,target)
            exact=np.array([endpoint[0],endpoint[1],endpoint[2]+.250943615])
            start=self.state(actor)['position'];wide=bool(self.scenario['cooperation'].get('exploration'))
            peers=[self.state(a)['position'] for a in self.robots if a!=actor and self.kinds[a]=='ground' and math.dist(start[:2],self.state(a)['position'][:2])<8.] if wide else []
            if self.scenario.get('long_road_navigation') and not peers:
                from .road_navigation import reusable_approach
                if reusable_approach(start,self._long_approach_anchors.get(actor),target,self.paths.get(actor,[])):
                    self._move_requests[actor]=target;return True
            observed=self.camera_estimates.get(actor) if wide else None
            # This is the actor's received/native estimate, never target_state().
            # A crossing approach must go around the load before taking its side.
            direct=wide and actor not in self.surface_map.patrol_masks and direct_segment_supported(self.surface_map,start,target) and peer_segment_clear(start,target,peers) and (not observed or peer_segment_clear(start,target,[observed['position']],1.25))
            self.controllers[actor].allow_reverse=direct
            if direct:
                self.paths[actor]=[];self.targets[actor]=exact;self._move_requests[actor]=target;return True
            if peers or observed:
                from .scene_automation import NavigationError
                try:route=approach_navigation(self.surface_map,start,peers,observed).plan(start[:2],target,actor=actor)
                except NavigationError:
                    # A blocked approach must wait for the moving estimate or
                    # peer to clear, not fall back to a route through the load.
                    self.stop(actor);return False
                else:
                    self.paths[actor]=[np.array([p[0],p[1],p[2]+.250943615]) for p in route[1:]]
                    self.targets[actor]=self.paths[actor].pop(0) if self.paths[actor] else exact
                    self.controllers[actor].tolerance=.04
            else:super().move(actor,target)
            if self.paths[actor]:self.paths[actor].append(exact)
            elif np.linalg.norm(self.targets[actor][:2]-exact[:2])>.001:self.paths[actor].append(exact)
            else:self.targets[actor]=exact
        else:super().move(actor,target)
        self._move_requests[actor]=target
        if self.kinds[actor]=='ground':self._long_approach_anchors[actor]=list(target)
        return True

    def stop(self,actor):super().stop(actor);self._move_requests.pop(actor,None);self._long_approach_anchors.pop(actor,None)
    def observer_rgb(self):
        rgba=np.asarray(self.observer_camera.get_rgba())
        if rgba.ndim!=3:raise RuntimeError('native tracker image unavailable')
        return rgba[:,:,:3].astype(np.uint8)
    def reset_episode(self):
        self.director_focus = self.director_pair = None
        self.cooperation_time=-1.;self.camera_mode='search';self._target_ready=False;super().reset_episode()
        self._target_ready=not self.visual_inspection and not self.patrol_only
        self._previous_target=None;self._move_requests={};self._long_approach_anchors={};self._heading=.3
        self.target_audit.update(runtime_pose_writes=0,force_steps=0,distance_m=0.,maximum_speed_mps=0.,support_violations=0)
