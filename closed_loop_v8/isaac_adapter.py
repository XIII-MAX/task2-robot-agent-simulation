"""Isaac main-thread physical control and actual rendered RGB.

Robot root poses are only authored at spawn/reset. Wheel joints and body
wrenches drive every subsequent movement; state is read back from PhysX.
"""
from pathlib import Path
import math
import os
import time
import json
import numpy as np
from .geometry import camera_quaternion, yaw_from_quaternion, quaternion_matrix
from .controllers import DifferentialController, FlightController, WheelRateLimiter
from .scene_automation import SurfaceMap


class IsaacAdapter:
    def __init__(self, scenario, output_dir):
        from .physical_contract import validate_contract,static_points
        validate_contract(scenario)
        self.scenario,self.output_dir=scenario,Path(output_dir)
        self.output_dir.mkdir(parents=True,exist_ok=True)
        self._startup_started=time.perf_counter();self._startup_history=[]
        self._startup_phase('启动 Isaac 引擎')
        self.dt=1/120;self.frame=0;self.closed=False
        self.surface_map=SurfaceMap.load(scenario['navigation_map']) if scenario.get('navigation_map') else None
        self.paths={};self.face_targets={};self.response_authorized=set();self.response_surface=None;self._inspection_samples={};self.wheel_rate_limiters={}
        self._initial_overview=(list(scenario.get('camera_eye',[5,-7,5])),list(scenario.get('camera_target',[0,0,.5])))
        self.surface_audit={'checked_frames':0,'violations':0,'minimum_ground_clearance_m':None,'maximum_ground_clearance_m':None,
                                       'shared_visual_collision_mesh':bool(scenario.get('terrain_visible'))}
        self.peer_audit={'ground_minimum_separation_m':None,'aerial_minimum_separation_m':None,'yield_frames':0}
        self.surface_audit.update(gaussian_body_guard_enabled=bool(scenario.get('require_gaussian_body_guard')),gaussian_body_violations=0)
        if scenario.get('terrain_visible') and not scenario.get('gaussian_activity_exclusion'):
            raise ValueError('visible local mesh requires removal of overlapping Gaussian support')
        os.environ.setdefault('ACCEPT_EULA','Y');os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
        from isaacsim import SimulationApp
        self.app=SimulationApp({'headless':True,'width':1280,'height':720,'multi_gpu':False,
                                'active_gpu':int(scenario.get('active_gpu',0)),'physics_gpu':int(scenario.get('active_gpu',0)),'anti_aliasing':scenario.get('render_aa',3)})
        self._startup_phase('加载场景与碰撞几何')
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation, RigidPrim
        from isaacsim.core.utils.stage import add_reference_to_stage
        from isaacsim.sensors.camera import Camera
        from pxr import UsdGeom,UsdPhysics,UsdLux,UsdShade,Sdf,Gf,PhysxSchema
        import omni.usd
        self.world=World(stage_units_in_meters=1.,physics_dt=self.dt,rendering_dt=1/30)
        self.stage=omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage,1.);UsdGeom.SetStageUpAxis(self.stage,UsdGeom.Tokens.z)
        material=UsdShade.Material.Define(self.stage,'/World/PhysicsMaterial')
        physics_material=UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        coefficients=scenario.get('physics_material',{'static_friction':.8,'dynamic_friction':.65,'restitution':0.})
        physics_material.CreateStaticFrictionAttr(float(coefficients['static_friction']))
        physics_material.CreateDynamicFrictionAttr(float(coefficients['dynamic_friction']))
        physics_material.CreateRestitutionAttr(float(coefficients['restitution']))
        def bind_physics(prim,binding=material):UsdShade.MaterialBindingAPI.Apply(prim).Bind(binding,materialPurpose='physics')
        self.world.scene.add_default_ground_plane(z_position=float(scenario.get('floor_z',0)))
        if scenario.get('hide_ground'):
            UsdGeom.Imageable(self.stage.GetPrimAtPath('/World/defaultGroundPlane')).MakeInvisible()
        dome=UsdLux.DomeLight.Define(self.stage,'/World/Lighting/Sky');dome.CreateIntensityAttr(500)
        sun=UsdLux.DistantLight.Define(self.stage,'/World/Lighting/Sun');sun.CreateIntensityAttr(1200)
        UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-35,-25,-15))
        self.robots={};self.bodies={};self.controllers={};self.targets={};self.kinds={}
        self._action_type=__import__('isaacsim.core.utils.types',fromlist=['ArticulationAction']).ArticulationAction
        scene_path=scenario.get('scene_usd')
        self.nurec_volumes=0
        if scene_path:
            if not Path(scene_path).is_file():raise FileNotFoundError(scene_path)
            scene=add_reference_to_stage(scene_path,'/World/Reconstruction')
            xf=UsdGeom.Xformable(scene);xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(*scenario.get('scene_translation',[0,0,0])))
            q=scenario.get('scene_orientation',[.70710678,-.70710678,0,0])
            xf.AddOrientOp().Set(Gf.Quatf(float(q[0]),Gf.Vec3f(*map(float,q[1:]))))
            xf.AddScaleOp().Set(Gf.Vec3f(float(scenario.get('scene_scale',1))))
            for child in self.stage.Traverse():
                if str(child.GetPath()).startswith('/World/Reconstruction/') and child.GetTypeName()=='Volume':
                    if child.GetAttribute('omni:nurec:isNuRecVolume').Get():self.nurec_volumes+=1
                    if 'scene_crop_min' in scenario:
                        child.GetAttribute('omni:nurec:crop:minBounds').Set(Gf.Vec3f(*scenario['scene_crop_min']))
                        child.GetAttribute('omni:nurec:crop:maxBounds').Set(Gf.Vec3f(*scenario['scene_crop_max']))
            if scenario.get('require_nurec'):
                resolved=[a.Get() for child in self.stage.Traverse() if str(child.GetPath()).startswith('/World/Reconstruction/')
                          and child.GetTypeName()=='OmniNuRecFieldAsset' for a in child.GetAttributes() if a.GetName()=='filePath']
                if not self.nurec_volumes or not resolved or not all(p.resolvedPath for p in resolved):
                    raise RuntimeError('mission NuRec Volume/field asset unresolved')
        terrain=scenario.get('terrain_npz')
        if terrain:
            from pxr import Vt
            data=np.load(terrain);mesh=UsdGeom.Mesh.Define(self.stage,'/World/Collision/Terrain')
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(static_points(data['vertices'],scenario,'terrain').astype(np.float32)))
            mesh.CreateFaceVertexCountsAttr([3]*len(data['faces']))
            mesh.CreateFaceVertexIndicesAttr(data['faces'].ravel().tolist());mesh.CreateSubdivisionSchemeAttr('none')
            UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
            UsdPhysics.CollisionAPI(mesh).CreateCollisionEnabledAttr(True)
            UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('none')
            PhysxSchema.PhysxCollisionAPI.Apply(mesh.GetPrim()).CreateRestOffsetAttr(0.)
            if scenario.get('terrain_visible'):
                if scenario.get('terrain_double_sided') or scenario.get('terrain_texture'):mesh.CreateDoubleSidedAttr(True)
                if scenario.get('terrain_texture'):
                    texture_path=Path(scenario['terrain_texture']).resolve()
                    if not texture_path.is_file() or 'uv' not in data or data['uv'].shape!=(len(data['vertices']),2):
                        raise ValueError('textured ground requires an existing atlas and per-vertex UVs')
                    uv=UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.vertex)
                    uv.Set(Vt.Vec2fArray.FromNumpy(data['uv']))
                    baked=UsdShade.Material.Define(self.stage,'/World/TexturedGroundMaterial')
                    shader=UsdShade.Shader.Define(self.stage,'/World/TexturedGroundMaterial/Surface');shader.CreateIdAttr('UsdPreviewSurface')
                    reader=UsdShade.Shader.Define(self.stage,'/World/TexturedGroundMaterial/UV');reader.CreateIdAttr('UsdPrimvarReader_float2')
                    reader.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st');reader.CreateOutput('result',Sdf.ValueTypeNames.Float2)
                    texture=UsdShade.Shader.Define(self.stage,'/World/TexturedGroundMaterial/Texture');texture.CreateIdAttr('UsdUVTexture')
                    texture.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(str(texture_path))
                    texture.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB')
                    texture.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(),'result')
                    texture.CreateOutput('rgb',Sdf.ValueTypeNames.Float3)
                    shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set((0.,0.,0.))
                    shader.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(texture.ConnectableAPI(),'rgb')
                    baked.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(baked)
                if 'colors' in data:
                    primvar=UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('displayColor',Sdf.ValueTypeNames.Color3fArray,UsdGeom.Tokens.vertex)
                    primvar.Set(Vt.Vec3fArray.FromNumpy(data['colors']))
                    if scenario.get('terrain_emissive'):
                        baked=UsdShade.Material.Define(self.stage,'/World/BakedGroundMaterial')
                        shader=UsdShade.Shader.Define(self.stage,'/World/BakedGroundMaterial/Surface');shader.CreateIdAttr('UsdPreviewSurface')
                        reader=UsdShade.Shader.Define(self.stage,'/World/BakedGroundMaterial/Color');reader.CreateIdAttr('UsdPrimvarReader_float3')
                        reader.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('displayColor')
                        reader.CreateOutput('result',Sdf.ValueTypeNames.Float3)
                        shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set((0.,0.,0.))
                        shader.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(reader.ConnectableAPI(),'result')
                        baked.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(baked)
            else:UsdGeom.Imageable(mesh).MakeInvisible()
            bind_physics(mesh.GetPrim())
        if scenario.get('obstacle_mesh_npz'):
            from pxr import Vt
            data=np.load(scenario['obstacle_mesh_npz']);mesh=UsdGeom.Mesh.Define(self.stage,'/World/Collision/SceneObstacles')
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(static_points(data['vertices'],scenario,'obstacles').astype(np.float32)));mesh.CreateFaceVertexCountsAttr([3]*len(data['faces']))
            mesh.CreateFaceVertexIndicesAttr(data['faces'].ravel().tolist());mesh.CreateSubdivisionSchemeAttr('none')
            UsdPhysics.CollisionAPI.Apply(mesh.GetPrim());UsdGeom.Imageable(mesh).MakeInvisible();bind_physics(mesh.GetPrim())
            UsdPhysics.CollisionAPI(mesh).CreateCollisionEnabledAttr(True)
            UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('none')
            PhysxSchema.PhysxCollisionAPI.Apply(mesh.GetPrim()).CreateRestOffsetAttr(0.)
        self._materials={}
        for name,color in [('body',(.065,.12,.17)),('wheel',(.018,.022,.027)),('drone',(.12,.14,.16)),('target',(.92,.18,.14))]:
            material=UsdShade.Material.Define(self.stage,f'/World/Materials/{name}')
            shader=UsdShade.Shader.Define(self.stage,f'/World/Materials/{name}/Surface')
            shader.CreateIdAttr('UsdPreviewSurface');shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(color)
            shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.48)
            material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
            self._materials[name]=material
        for index,box in enumerate(scenario.get('collision_boxes',[])):
            prim=UsdGeom.Cube.Define(self.stage,f'/World/Collision/Box{index}')
            prim.CreateSizeAttr(1.)
            xf=UsdGeom.Xformable(prim);xf.AddTranslateOp().Set(Gf.Vec3d(*box['center']));xf.AddScaleOp().Set(Gf.Vec3f(*box['size']))
            UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
            bind_physics(prim.GetPrim())
            if scenario.get('show_collision',False):UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(self._materials['wheel'])
            else:UsdGeom.Imageable(prim).MakeInvisible()
        self.dynamic_objects={}
        for box in scenario.get('dynamic_boxes',[]):
            path='/World/Dynamic/'+box['id'];prim=UsdGeom.Cube.Define(self.stage,path);prim.CreateSizeAttr(1.)
            xf=UsdGeom.Xformable(prim);xf.AddTranslateOp().Set(Gf.Vec3d(*box['center']));xf.AddScaleOp().Set(Gf.Vec3f(*box['size']))
            UsdPhysics.CollisionAPI.Apply(prim.GetPrim());UsdPhysics.RigidBodyAPI.Apply(prim.GetPrim())
            if box.get('disable_gravity'):PhysxSchema.PhysxRigidBodyAPI.Apply(prim.GetPrim()).CreateDisableGravityAttr(True)
            if box.get('contact_report'):PhysxSchema.PhysxContactReportAPI.Apply(prim.GetPrim()).CreateThresholdAttr(0.)
            UsdPhysics.MassAPI.Apply(prim.GetPrim()).CreateMassAttr(float(box['mass']));bind_physics(prim.GetPrim())
            UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(self._materials['target'])
            body=RigidPrim(prim_paths_expr=path,name=box['id']);self.world.scene.add(body);self.dynamic_objects[box['id']]=body
        root=Path('/home/dataset-assist-0/assets/isaac_robots')
        self._startup_phase('加载机器人并检查单位')
        starts=scenario.get('starts',{'G1':[-2,0,.27],'U1':[0,0,2]})
        self.robot_assets={}
        for agent_id,start in starts.items():
            kind='ground' if agent_id.startswith('G') else 'aerial'
            path=f'/World/Robots/{agent_id}'
            asset=root/('carter/carter_v1.usd' if kind=='ground' else 'crazyflie/cf2x.usd')
            derived=Path('/home/dataset-assist-0/assets/derived_robot_models/carter/carter_v1.usd')
            original_materials=kind=='ground' and derived.is_file()
            if original_materials:asset=derived
            if not asset.is_file():raise FileNotFoundError(asset)
            self.robot_assets[agent_id]=str(asset)
            prim=add_reference_to_stage(str(asset),path)
            if kind=='ground' and scenario.get('long_road_navigation'):
                # The small passive caster becomes unstable on long mesh
                # traversals with the asset's low velocity-iteration budget.
                # Solve contacts/joints more accurately; keep native dynamics.
                solver=PhysxSchema.PhysxArticulationAPI.Apply(prim)
                for key,default,create in (
                    ('ground_solver_position_iterations',32,solver.CreateSolverPositionIterationCountAttr),
                    ('ground_solver_velocity_iterations',8,solver.CreateSolverVelocityIterationCountAttr)):
                    value=scenario.get(key,default)
                    if isinstance(value,bool) or not isinstance(value,int) or not 1<=value<=255:raise ValueError('invalid ground solver iteration count')
                    create(value)
            yaw=float(scenario.get('robot_start_yaws',{}).get(agent_id,0.))
            robot=self.world.scene.add(SingleArticulation(path,name=agent_id,position=np.array(start,dtype=float),orientation=np.array([np.cos(yaw/2),0,0,np.sin(yaw/2)])))
            for child in self.stage.Traverse():
                if not str(child.GetPath()).startswith(path+'/'):continue
                if child.IsA(UsdGeom.Mesh):
                    if not original_materials:
                        mat='wheel' if 'wheel' in str(child.GetPath()).lower() else ('body' if kind=='ground' else 'drone')
                        UsdShade.MaterialBindingAPI.Apply(child).Bind(self._materials[mat])
                if child.HasAPI(UsdPhysics.RigidBodyAPI):
                    body_api=PhysxSchema.PhysxRigidBodyAPI.Apply(child)
                    body_api.CreateLinearDampingAttr(.02);body_api.CreateAngularDampingAttr(.02)
                if kind=='ground' and scenario.get('long_road_navigation') and child.IsA(UsdPhysics.RevoluteJoint) and child.GetName() in ('left_wheel','right_wheel'):
                    torque=float(scenario.get('ground_motor_torque_limit_nm',40.))
                    if not np.isfinite(torque) or torque<=0:raise ValueError('finite positive ground motor torque required')
                    UsdPhysics.DriveAPI.Apply(child,'angular').CreateMaxForceAttr(torque)
            self.robots[agent_id]=robot;self.kinds[agent_id]=kind
            self.targets[agent_id]=np.array(start,dtype=float)
            if kind=='ground':
                if scenario.get('long_road_navigation'):self.wheel_rate_limiters[agent_id]=WheelRateLimiter(float(scenario.get('wheel_acceleration_limit_rad_s2',4.)))
                self.controllers[agent_id]=DifferentialController(wheel_radius=.24,wheel_base=.6284,
                    max_speed=float(scenario.get('ground_cruise_speed',.35 if self.surface_map else .65)),tolerance=.04 if self.surface_map else .3)
            else:
                self.controllers[agent_id]=FlightController(.0282,max_speed=float(scenario.get('aerial_speed',1.2)))
                body=RigidPrim(prim_paths_expr=path+'/body',name=agent_id+'_body')
                self.world.scene.add(body);self.bodies[agent_id]=body
        # Visible task marker: semantic verification/arrival, not a fake transported human.
        self.target_position=np.array(scenario.get('object_position',[0,0,.04]),dtype=float)
        target=UsdGeom.Cylinder.Define(self.stage,'/World/TaskMarker');target.CreateRadiusAttr(.22);target.CreateHeightAttr(.06)
        UsdGeom.Xformable(target).AddTranslateOp().Set(Gf.Vec3d(*self.target_position))
        UsdShade.MaterialBindingAPI.Apply(target.GetPrim()).Bind(self._materials['target'])
        if scenario.get('incident'):
            UsdGeom.Imageable(target.GetPrim()).MakeInvisible();self._create_incident_box()
        self.camera=Camera('/World/Cameras/Overview',resolution=tuple(scenario.get('resolution',[1280,720])))
        self.inspection_camera=None
        self.sensor_camera=None;self.sensor_actor=None
        from .view_camera import OrbitCamera
        self.orbit=OrbitCamera(scenario.get('camera_eye',[5,-7,5]),scenario.get('camera_target',[0,0,.5]))
        self.follow_cameras={a:Camera(f'/World/Cameras/{a}',resolution=tuple(scenario.get('follow_resolution',[640,360]))) for a in scenario.get('follow_camera_agents',list(self.robots)) if a in self.robots}
        from .stage_audit import audit_import
        self.import_audit=audit_import(self)
        self.import_audit['ground_articulation_solver']={a:{
            'position_iterations':PhysxSchema.PhysxArticulationAPI(self.stage.GetPrimAtPath('/World/Robots/'+a)).GetSolverPositionIterationCountAttr().Get(),
            'velocity_iterations':PhysxSchema.PhysxArticulationAPI(self.stage.GetPrimAtPath('/World/Robots/'+a)).GetSolverVelocityIterationCountAttr().Get()}
            for a in self.robots if self.kinds[a]=='ground' and scenario.get('long_road_navigation')}
        import json
        (self.output_dir/'import_audit.json').write_text(json.dumps(self.import_audit,indent=2))
        if not self.import_audit['import_invariants_passed']:
            (self.output_dir/'failure.json').write_text(json.dumps({'type':'ImportInvariantError',
                'error':'scene import/unit invariants failed; inspect import_audit.json'}))
            self.app.close()
            raise ValueError('scene import/unit invariants failed; inspect import_audit.json')
        self._startup_phase('初始化物理与主相机')
        self.world.reset()
        # Isaac's accessor multiplies by 10 when authoring USD focalLength.
        # 1.8 here authors 18mm against the default 20.955mm sensor width.
        self.camera.initialize();self.camera.set_focal_length(1.8)
        if self.inspection_camera:
            self.inspection_camera.initialize();self.inspection_camera.set_focal_length(1.8)
            self.inspection_camera.set_clipping_range(.03,10000.)
            pose=self.orbit.pose()
            self.inspection_camera.set_world_pose(position=np.array(pose['eye']),orientation=camera_quaternion(pose['eye'],pose['target']),camera_axes='usd')
        camera_distance=np.linalg.norm(np.array(scenario.get('camera_eye',[5,-7,5]))-scenario.get('camera_target',[0,0,.5]))
        self.camera.set_clipping_range(.05,max(500.,float(camera_distance)*3))
        for cam in self.follow_cameras.values():
            cam.initialize();cam.set_focal_length(1.5);cam.set_clipping_range(.01,500.)
        for a,robot in self.robots.items():
            if self.kinds[a]=='ground':
                damping=np.zeros(robot.num_dof)
                damping[[robot.get_dof_index('left_wheel'),robot.get_dof_index('right_wheel')]]=120.
                robot.get_articulation_controller().set_gains(kps=np.zeros(robot.num_dof),kds=damping)
        self.wheels={a:[r.get_dof_index('left_wheel'),r.get_dof_index('right_wheel')]
                     for a,r in self.robots.items() if self.kinds[a]=='ground'}
        self._audit_ground_actuators()
        self._update_cameras()
        for _ in range(8):self.tick()
        self._startup_phase('场景已就绪',ready=True)
        print('[v8] physical robots ready',list(self.robots),flush=True)

    def _audit_ground_actuators(self):
        if not self.scenario.get('long_road_navigation'):return
        import json
        declared=float(self.scenario.get('ground_motor_torque_limit_nm',40.));limits={}
        for actor,robot in self.robots.items():
            if self.kinds[actor]!='ground':continue
            actual=np.asarray(robot._articulation_view.get_max_efforts(joint_indices=np.array(self.wheels[actor])),dtype=float).reshape(-1)
            if len(actual)!=2 or not np.isfinite(actual).all() or not np.allclose(actual,declared,rtol=1e-6,atol=1e-6):raise RuntimeError('native ground motor torque limit not enforced for '+actor)
            limits[actor]={'runtime_maximum_efforts_nm':actual.tolist(),'declared_limit_nm':declared,'provenance':'simulation actuator limit, not measured Carter hardware calibration'}
        self.import_audit['ground_drive_limits']=limits
        (self.output_dir/'import_audit.json').write_text(json.dumps(self.import_audit,indent=2))

    def _startup_phase(self,phase,ready=False):
        self._startup_history.append({'phase':phase,'seconds':time.perf_counter()-self._startup_started})
        (self.output_dir/'startup.json').write_text(json.dumps({'phase':phase,'ready':ready,'warm':False,'phases':self._startup_history}))

    def state(self,agent_id):
        robot=self.robots[agent_id]
        p,q=robot.get_world_pose()
        velocity=robot.get_linear_velocity();omega=robot.get_angular_velocity()
        return {'id':agent_id,'kind':self.kinds[agent_id],'position':np.asarray(p).tolist(),
                'orientation':np.asarray(q).tolist(),'velocity':np.asarray(velocity).tolist(),
                'angular_velocity':np.asarray(omega).tolist()}

    def position(self,agent_id):return self.state(agent_id)['position'][:2]

    def move(self,agent_id,target):
        p=np.asarray(target,dtype=float)
        if p.shape not in ((2,),(3,)) or not np.isfinite(p).all():raise ValueError('invalid target')
        current=self.state(agent_id)['position']
        z=current[2] if self.kinds[agent_id]=='ground' else (p[2] if len(p)==3 else self.targets[agent_id][2])
        if self.surface_map:
            preset=self.scenario.get('sector_routes',{}).get(agent_id)
            if preset and np.linalg.norm(p[:2]-np.array(self.scenario['sectors'][agent_id][:2]))<1e-5 and np.linalg.norm(np.array(current[:2])-preset[0][:2])<.5:
                if not all(self.surface_map.is_safe(w[:2]) for w in preset):raise ValueError('prepared sector route is no longer supported')
                route=preset
            else:
                nav=self._response_navigation() if agent_id in self.response_authorized else self.surface_map
                route=nav.plan(current[:2],p[:2],kind=self.kinds[agent_id],actor=agent_id)
            self.paths[agent_id]=[]
            for waypoint in route[1:]:
                height=waypoint[2]+.250943615 if self.kinds[agent_id]=='ground' else max(z,waypoint[2]+.4)
                self.paths[agent_id].append(np.array([*waypoint[:2],height]))
            if self.kinds[agent_id]=='ground':self.controllers[agent_id].tolerance=.04;self.controllers[agent_id].speed=.35
            self.targets[agent_id]=self.paths[agent_id].pop(0) if self.paths[agent_id] else np.array([p[0],p[1],z])
            length=sum(np.linalg.norm(np.asarray(b)-a) for a,b in zip([current,self.targets[agent_id].tolist(),*map(list,self.paths[agent_id])],[self.targets[agent_id].tolist(),*map(list,self.paths[agent_id])]))
            return {'path_length_m':float(length),'eta_seconds':float(length/(.22 if self.kinds[agent_id]=='ground' else 1.))}
        else:self.targets[agent_id]=np.array([p[0],p[1],z])

    def stop(self,agent_id):
        self.face_targets.pop(agent_id,None)
        if agent_id in self.wheel_rate_limiters:self.wheel_rate_limiters[agent_id].reset()
        self.paths[agent_id]=[];self.targets[agent_id]=np.array(self.state(agent_id)['position'])

    def _create_incident_box(self):
        from pxr import UsdGeom,UsdPhysics,UsdShade,Sdf,Gf
        definition=self.scenario['incident'];self._incident_path='/World/Incidents/'+definition.get('id','A1')
        self._incident_box=UsdGeom.Cube.Define(self.stage,self._incident_path);self._incident_box.CreateSizeAttr(1.)
        xf=UsdGeom.Xformable(self._incident_box);xf.AddTranslateOp().Set(Gf.Vec3d(*definition['position']));xf.AddScaleOp().Set(Gf.Vec3f(*definition.get('size',[.6,.6,.8])))
        UsdPhysics.CollisionAPI.Apply(self._incident_box.GetPrim()).CreateCollisionEnabledAttr(False)
        material=UsdShade.Material.Define(self.stage,'/World/Materials/Incident')
        self._incident_shader=UsdShade.Shader.Define(self.stage,'/World/Materials/Incident/Surface');self._incident_shader.CreateIdAttr('UsdPreviewSurface')
        self._incident_shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set((.9,.05,.02));self._incident_shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.65)
        material.CreateSurfaceOutput().ConnectToSource(self._incident_shader.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(self._incident_box.GetPrim()).Bind(material)
        self._incident_mark=UsdGeom.Cylinder.Define(self.stage,'/World/IncidentMarks/'+definition.get('id','A1'));self._incident_mark.CreateRadiusAttr(float(definition.get('keepout_radius',1.1)));self._incident_mark.CreateHeightAttr(.015)
        p=definition['position'];size=definition.get('size',[.6,.6,.8]);UsdGeom.Xformable(self._incident_mark).AddTranslateOp().Set(Gf.Vec3d(p[0],p[1],p[2]-size[2]/2+.02))
        self._incident_mark.CreateDisplayColorAttr([(1.,.55,.02)]);self.set_incident_state('inactive')

    def set_incident_state(self,status):
        from pxr import UsdGeom,UsdPhysics
        active=status!='inactive';imageable=UsdGeom.Imageable(self._incident_box.GetPrim())
        imageable.MakeVisible() if active else imageable.MakeInvisible()
        UsdPhysics.CollisionAPI(self._incident_box.GetPrim()).GetCollisionEnabledAttr().Set(active)
        mark=UsdGeom.Imageable(self._incident_mark.GetPrim());mark.MakeVisible() if status=='contained' else mark.MakeInvisible()
        self._incident_shader.GetInput('diffuseColor').Set((1.,.5,.02) if status=='contained' else (.9,.05,.02))

    def _response_navigation(self):
        if self.response_surface is None:
            self.response_surface=SurfaceMap.load(self.scenario['navigation_map']);self.response_surface.patrol_masks={}
            self.response_surface.safe &= self.response_surface.body_clear_safe
            definition=self.scenario['incident'];origin=self.response_surface.origin;step=self.response_surface.step
            radius=float(definition.get('keepout_radius',1.1));p=np.array(definition['position'][:2]);shape=self.response_surface.safe.shape
            lo=np.maximum(0,np.floor((p-radius-origin)/step).astype(int));hi=np.minimum(shape,np.ceil((p+radius-origin)/step).astype(int)+1)
            x,y=np.ogrid[lo[0]:hi[0],lo[1]:hi[1]];block=np.hypot(origin[0]+x*step-p[0],origin[1]+y*step-p[1])<=radius
            self.response_surface.safe[lo[0]:hi[0],lo[1]:hi[1]] &= ~block
        return self.response_surface

    def response_candidate(self,actor,obj):
        if self.kinds.get(actor)!='ground':return None
        nav=self._response_navigation();p=np.array(obj['position'][:2]);center=np.array(nav.cell(p));choices=[]
        for dx in range(-3,4):
            for dy in range(-3,4):
                c=center+[dx,dy]
                if np.any(c<0) or np.any(c>=nav.safe.shape) or not nav.safe[tuple(c)]:continue
                target=nav.origin+c*nav.step;root=np.r_[target,nav.z(target)+.250943615]
                if not 1.15<=np.linalg.norm(root-np.array(obj['position']))<=float(self.scenario.get('inspection_range',1.8))-.05:continue
                try:path=nav.plan(self.state(actor)['position'][:2],target,'ground')
                except ValueError:continue
                length=sum(np.linalg.norm(np.array(b[:2])-a[:2]) for a,b in zip(path,path[1:]));choices.append((length,target.tolist()))
        if not choices:return None
        length,target=min(choices,key=lambda x:x[0]);return {'actor':actor,'path_length_m':float(length),'approach_position':target,'capabilities':['verify','isolate']}

    def authorize_incident_response(self,actor,target):
        self._response_navigation().plan(self.state(actor)['position'][:2],target,'ground');self.response_authorized.add(actor)

    def incident_visible(self,actor,obj,inspection=False):
        from .sensors import sensor_camera_pose
        from omni.physx import get_physx_scene_query_interface
        state=self.state(actor);eye,target=sensor_camera_pose(state,'onboard',nadir=bool(self.scenario.get('aerial_camera_nadir')),ground_mount=self.scenario.get('ground_camera_mount'))
        point=np.array(obj['position'],float)
        if not inspection:
            point[2]+=self.scenario['incident'].get('size',[.6,.6,.8])[2]/2+.002
            if eye[2]<=point[2]:return False # Top-facing semantic identifier.
        delta=point-eye;distance=float(np.linalg.norm(delta))
        if distance<.01 or distance>float(self.scenario.get('sensor_far_clip',5000.)):return False
        if not inspection and state['kind']=='ground' and distance>self.scenario['sensor_radius']['ground']:return False
        if not inspection and (eye[2]-point[2])/distance<float(self.scenario['incident'].get('semantic_tag_min_view_cosine',.5)):return False
        rotation=quaternion_matrix(camera_quaternion(eye,target));local=rotation.T@delta;depth=-local[2]
        focal=float(self.scenario.get('aerial_camera_focal_mm',15.)) if state['kind']=='aerial' else 15.
        tan_h=20.955/(2*focal)
        if depth<=0 or abs(local[0]/depth)>tan_h or abs(local[1]/depth)>tan_h/(16/9):return False
        hit=get_physx_scene_query_interface().raycast_closest(eye.tolist(),(delta/distance).tolist(),distance+.08)
        visible=bool(hit.get('hit')) and str(hit.get('collision','')).startswith(self._incident_path)
        return visible and (inspection or float(hit.get('normal',[0,0,0])[2])>.5)

    def inspection_evidence(self,actor,obj):
        if actor in self._inspection_samples:return self._inspection_samples[actor]
        state=self.state(actor);p=np.array(state['position']);target=np.array(obj['position']);delta=target[:2]-p[:2]
        desired=float(np.arctan2(delta[1],delta[0]));self.face_targets[actor]=desired
        error=(desired-yaw_from_quaternion(state['orientation'])+np.pi)%(2*np.pi)-np.pi
        if abs(error)>.10 or np.linalg.norm(state['velocity'])>.05 or not self.incident_visible(actor,obj,inspection=True):return None
        import base64,hashlib,json,io
        from PIL import Image
        folder=self.output_dir/'evidence'/obj['id'];folder.mkdir(parents=True,exist_ok=True)
        snapshot=self.sensor_snapshot(actor,self.sensor_time);rgb=base64.b64decode(snapshot['camera'].pop('image').split(',',1)[1])
        pixels=np.asarray(Image.open(io.BytesIO(rgb)).convert('RGB')).astype(float)/255
        camera=snapshot['camera'];rotation=quaternion_matrix(camera_quaternion(camera['eye_world_m'],camera['target_world_m']))
        local=rotation.T@(np.array(obj['position'])-camera['eye_world_m']);intrinsics=np.array(camera['intrinsics']);depth=-local[2]
        if depth<=0:return None
        u=int(round(intrinsics[0,0]*local[0]/depth+intrinsics[0,2]));v=int(round(intrinsics[1,2]-intrinsics[1,1]*local[1]/depth))
        if not 0<=u<pixels.shape[1] or not 0<=v<pixels.shape[0]:return None
        roi=pixels[max(0,v-20):min(pixels.shape[0],v+21),max(0,u-20):min(pixels.shape[1],u+21)]
        red=(roi[...,0]>.4)&(roi[...,0]>roi[...,1]*1.3)&(roi[...,0]>roi[...,2]*1.3) if roi.size else np.zeros(0,bool)
        red_fraction=float(red.mean()) if red.size else 0.
        if red_fraction<.05:
            (folder/(actor+'_visibility_diagnostic.jpg')).write_bytes(rgb)
            return None
        path=folder/(actor+'_rgb.jpg');path.write_bytes(rgb);meta=folder/(actor+'_sensors.json');meta.write_text(json.dumps(snapshot,indent=2))
        result={'actor':actor,'sim_time':self.sensor_time,'rgb_path':str(path),'sensor_metadata':str(meta),'rgb_sha256':hashlib.sha256(rgb).hexdigest(),
                'ray_hit_path':self._incident_path,'distance_m':float(np.linalg.norm(p-target)),'rendered_alert_roi_red_fraction':red_fraction,
                'generative_repair_applied':False,'source':'actual native camera + PhysX line of sight + rendered marker ROI; simulator semantic label, not VLM'}
        self._inspection_samples[actor]=result;return result

    def direct_incident_view(self,snapshot):
        if not self.scenario.get('incident_director'):return
        obj=snapshot['incident'];phase=snapshot['phase']
        if phase in ('reporting','responding','isolating','resuming') and obj.get('position'):
            point=np.array(obj['position']);owner=obj.get('assigned_actor');p=np.array(self.state(owner)['position']) if owner else point
            center=(p+point)/2;distance=max(18.,float(np.linalg.norm(p-point))*1.4);eye=center+np.array([.35,-.65,.7])*distance
            self.scenario['camera_eye']=eye.tolist();self.scenario['camera_target']=center.tolist()
        else:self.scenario['camera_eye'],self.scenario['camera_target']=map(list,self._initial_overview)

    def camera_metadata(self):
        return {'eye':list(self.scenario['camera_eye']),'target':list(self.scenario['camera_target']),
                'resolution':list(self.scenario.get('resolution',[1280,720])),'focal_mm':18.}

    def _control(self):
        states={a:self.state(a) for a in self.robots}
        for a,robot in self.robots.items():
            s=states[a]
            dimensions=2 if self.kinds[a]=='ground' else 3
            if self.paths.get(a) and np.linalg.norm(np.array(s['position'])[:dimensions]-self.targets[a][:dimensions])<(.04 if dimensions==2 else .12):
                self.targets[a]=self.paths[a].pop(0)
            if self.kinds[a]=='ground':
                self.controllers[a].speed=float(self.scenario.get('ground_cruise_speed',.35 if self.surface_map else .65))
                if self.scenario.get('long_road_navigation') and not self.paths.get(a) and np.linalg.norm(self.targets[a][:2]-np.array(s['position'][:2]))<=3.:
                    self.controllers[a].speed=min(self.controllers[a].speed,.35)
                if self.paths.get(a):
                    direction=self.targets[a][:2]-np.array(s['position'][:2]);following=self.paths[a][0][:2]-self.targets[a][:2]
                    denominator=np.linalg.norm(direction)*np.linalg.norm(following)
                    if np.linalg.norm(direction)<.5 and denominator>1e-8 and direction@following/denominator<.8:self.controllers[a].speed=.18
                rates=self.controllers[a].command(s['position'],yaw_from_quaternion(s['orientation']),self.targets[a])
                if a in self.face_targets:
                    error=(self.face_targets[a]-yaw_from_quaternion(s['orientation'])+np.pi)%(2*np.pi)-np.pi
                    angular=float(np.clip(2.5*error,-1.4,1.4));rate=angular*self.controllers[a].base/(2*self.controllers[a].radius);rates=(-rate,rate)
                if a in self.wheel_rate_limiters:rates=self.wheel_rate_limiters[a].command(rates,self.dt)
                direction=self.targets[a][:2]-np.array(s['position'][:2]);norm=np.linalg.norm(direction)
                if norm>.04:
                    for b,peer in states.items():
                        if b==a or self.kinds[b]!='ground':continue
                        delta=np.array(peer['position'][:2])-s['position'][:2];distance=np.linalg.norm(delta)
                        if distance<1.4 and delta@direction/norm>0.25:
                            if a in self.wheel_rate_limiters:self.wheel_rate_limiters[a].reset()
                            rates=(0.,0.);self.peer_audit['yield_frames']+=1;break
                robot.apply_action(self._action_type(joint_velocities=np.array(rates),joint_indices=np.array(self.wheels[a])))
            else:
                force,torque=self.controllers[a].command(s['position'],s['orientation'],s['velocity'],s['angular_velocity'],self.targets[a])
                self.bodies[a].apply_forces_and_torques_at_pos(forces=force.astype('float32')[None],torques=torque.astype('float32')[None],is_global=False)

    def tick(self,render=True):
        for _ in range(4):
            self._control();self.world.step(render=False)
        self._update_cameras()
        if render:self.world.render()
        self.frame+=1
        if self.surface_map and self.scenario.get('require_surface_guard'):
            for actor in self.robots:
                state=self.state(actor);position=state['position']
                # Compare the physical foot with the actual visible mesh, not
                # with the old invisible plane or an agent-reported position.
                try:clearance=position[2]-self.surface_map.z(position[:2],reference=True,kind=state['kind'])
                except ValueError as exc:raise RuntimeError(f'{actor}: outside supported geometry at {position}') from exc
                if state['kind']=='ground':
                    if self.scenario.get('require_gaussian_body_guard') and not self.surface_map.body_is_clear(position[:2]):
                        self.surface_audit['gaussian_body_violations']+=1
                        raise RuntimeError(f'Gaussian body clearance guard failed for {actor}')
                    clearance-=self.import_audit['robots'][actor]['ground_contact_offset_m']
                    old=self.surface_audit['minimum_ground_clearance_m'];self.surface_audit['minimum_ground_clearance_m']=clearance if old is None else min(old,clearance)
                    old=self.surface_audit['maximum_ground_clearance_m'];self.surface_audit['maximum_ground_clearance_m']=clearance if old is None else max(old,clearance)
                    valid=-.08<=clearance<=.12
                else:valid=clearance>=.2
                if state['kind']=='aerial' and self.scenario.get('aerial_flight_band'):
                    low,high=self.scenario['aerial_flight_band'];valid=valid and low<=position[2]<=high
                if state['kind']=='aerial' and self.scenario.get('enforce_aerial_footprint'):
                    valid=valid and self.surface_map.aerial_is_safe(position[:2])
                self.surface_audit['checked_frames']+=1
                if not valid:
                    self.surface_audit['violations']+=1
                    raise RuntimeError(f'visible surface penetration/support guard failed for {actor}')
            for kind,prefix in [('ground','ground'),('aerial','aerial')]:
                peers=[self.state(a)['position'] for a in self.robots if self.kinds[a]==kind]
                for i,a in enumerate(peers):
                    for b in peers[i+1:]:
                        distance=float(np.linalg.norm(np.array(a)-b));key=prefix+'_minimum_separation_m';old=self.peer_audit[key]
                        self.peer_audit[key]=distance if old is None else min(old,distance)
                        if distance<(.85 if kind=='ground' else .2):raise RuntimeError('robot peer separation guard failed')

    def _update_cameras(self):
        eye=self.scenario.get('camera_eye',[5,-7,5]);target=self.scenario.get('camera_target',[0,0,.5])
        self.camera.set_world_pose(position=np.array(eye,dtype=float),orientation=camera_quaternion(eye,target),camera_axes='usd')
        for a,cam in self.follow_cameras.items():
            s=self.state(a);p=np.asarray(s['position'])
            delta=np.array([-1.2,-1.4,2.4]) if self.kinds[a]=='ground' else np.array([.25,-.32,.18])
            eye=p+delta;target=p+np.array([0,0,.15 if self.kinds[a]=='ground' else .01])
            cam.set_world_pose(position=eye,orientation=camera_quaternion(eye,target),camera_axes='usd')

    def rgb(self,agent_id=None):
        camera=self.follow_cameras[agent_id] if agent_id else self.camera
        rgba=np.asarray(camera.get_rgba())
        if rgba.ndim!=3 or rgba.shape[2]<3:raise RuntimeError('render not ready')
        return rgba[:,:,:3].astype(np.uint8)

    def inspect_view(self,command=None):
        """Render a separate camera; never tick physics or alter the recording view."""
        if not self.scenario.get('interactive_view'):raise ValueError('interactive camera is not enabled')
        if self.inspection_camera is None:
            from isaacsim.sensors.camera import Camera
            self.inspection_camera=Camera('/World/Cameras/Inspection',resolution=(1920,1080))
            self.inspection_camera.initialize();self.inspection_camera.set_focal_length(1.8)
            self.inspection_camera.set_clipping_range(.03,10000.)
        command=dict(command or {})
        preset=command.pop('preset',None)
        if preset is not None:
            if preset!='scene':raise ValueError('unknown camera preset')
            x0,x1,y0,y1=self.scenario['bounds'];z=float(np.median([s[2] for s in self.scenario['starts'].values()]))
            height=max((x1-x0)*.95,(y1-y0)*1.7,20.)
            command.update(reset=True,focus=[(x0+x1)/2,(y0+y1)/2,z],distance=height)
        actor=command.pop('actor',None)
        if actor is not None:
            if actor not in self.robots:raise ValueError('unknown focus actor')
            command.update(reset=True,focus=self.state(actor)['position'],distance=4. if self.kinds[actor]=='ground' else .7,orbit=[-.6,-.65])
        pose=self.orbit.update(command)
        self.inspection_camera.set_world_pose(position=np.array(pose['eye']),orientation=camera_quaternion(pose['eye'],pose['target']),camera_axes='usd')
        # Accumulate the renderer at the requested pose, with physics frozen.
        for _ in range(3):self.world.render()
        rgba=np.asarray(self.inspection_camera.get_rgba())
        if rgba.ndim!=3 or rgba.shape[2]<3:raise RuntimeError('inspection render not ready')
        import base64,io
        from PIL import Image
        image=io.BytesIO();Image.fromarray(rgba[:,:,:3].astype(np.uint8)).save(image,format='JPEG',quality=95,subsampling=0)
        return {'image':'data:image/jpeg;base64,'+base64.b64encode(image.getvalue()).decode(), 'camera':pose,
                'agents':{a:self.state(a) for a in self.robots}}

    def capture(self,path,agent_id=None):
        from PIL import Image
        Image.fromarray(self.rgb(agent_id)).save(path)
        return str(path)

    def sensor_snapshot(self,actor,sim_time,camera_mode='onboard'):
        if actor not in self.robots or camera_mode not in ('onboard','follow'):raise ValueError('unknown robot or camera mode')
        from isaacsim.sensors.camera import Camera
        from omni.physx import get_physx_scene_query_interface
        from .sensors import lidar_scan,sensor_camera_pose
        import base64,io
        from PIL import Image
        first=self.sensor_camera is None
        if first:
            self.sensor_camera=Camera('/World/Cameras/SelectedRobot',resolution=(960,540))
            self.sensor_camera.initialize();self.sensor_camera.set_focal_length(1.5);self.sensor_camera.set_clipping_range(.02,float(self.scenario.get('sensor_far_clip',150.)))
        state=self.state(actor)
        focal=float(self.scenario.get('aerial_camera_focal_mm',15.)) if state['kind']=='aerial' else 15.
        self.sensor_camera.set_focal_length(focal/10.)
        eye,target=sensor_camera_pose(state,camera_mode,nadir=bool(self.scenario.get('aerial_camera_nadir')),ground_mount=self.scenario.get('ground_camera_mount'))
        self.sensor_camera.set_world_pose(position=eye,orientation=camera_quaternion(eye,target),camera_axes='usd')
        for _ in range(8 if first else 3):self.world.render()
        rgba=np.asarray(self.sensor_camera.get_rgba())
        if rgba.ndim!=3 or rgba.shape[2]<3:raise RuntimeError('selected camera not ready')
        buffer=io.BytesIO();Image.fromarray(rgba[:,:,:3].astype(np.uint8)).save(buffer,format='JPEG',quality=95,subsampling=0)
        scan=lidar_scan(state,get_physx_scene_query_interface().raycast_closest,sim_time,
            max_range=float(self.scenario.get('lidar_max_range',{}).get(state['kind'],40.)),nadir=bool(self.scenario.get('aerial_camera_nadir')))
        return {'actor':actor,'sim_time':sim_time,'state':state,'camera':{'mode':camera_mode,'resolution':[960,540],
            'intrinsics':np.asarray(self.sensor_camera.get_intrinsics_matrix()).tolist(),'eye_world_m':eye.tolist(),
            'target_world_m':target.tolist(),'source':'isaac_native_rgb','generative_repair_applied':False,'external_observer':camera_mode!='onboard',
            'image':'data:image/jpeg;base64,'+base64.b64encode(buffer.getvalue()).decode()},'lidar':scan}

    def reset_episode(self):
        if self.scenario.get('incident'):self.set_incident_state('inactive')
        for limiter in self.wheel_rate_limiters.values():limiter.reset()
        self.face_targets={};self.response_authorized=set();self._inspection_samples={}
        self.scenario['camera_eye'],self.scenario['camera_target']=map(list,self._initial_overview)
        self.world.reset()
        self.paths={}
        self.surface_audit.update(checked_frames=0,violations=0,minimum_ground_clearance_m=None,maximum_ground_clearance_m=None,gaussian_body_violations=0)
        self.peer_audit.update(ground_minimum_separation_m=None,aerial_minimum_separation_m=None,yield_frames=0)
        self.targets={a:np.array(p,dtype=float) for a,p in self.scenario.get('starts',{'G1':[-2,0,.27],'U1':[0,0,2]}).items()}
        self.frame=0
        self.sensor_time=0.
        for actor,robot in self.robots.items():
            if self.kinds[actor]=='ground':
                damping=np.zeros(robot.num_dof);damping[self.wheels[actor]]=120.
                robot.get_articulation_controller().set_gains(kps=np.zeros(robot.num_dof),kds=damping)
        self._audit_ground_actuators()
        self._update_cameras()
        for _ in range(8):self.tick()

    def close(self):
        if not self.closed:
            self.closed=True
            if self.surface_map:
                import json
                (self.output_dir/'surface_guard.json').write_text(json.dumps(self.surface_audit,indent=2))
                (self.output_dir/'peer_guard.json').write_text(json.dumps(self.peer_audit,indent=2))
            self.app.close()
