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
from .controllers import DifferentialController, FlightController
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
        self.paths={};self.surface_audit={'checked_frames':0,'violations':0,'minimum_ground_clearance_m':None,'maximum_ground_clearance_m':None,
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
            self.robots[agent_id]=robot;self.kinds[agent_id]=kind
            self.targets[agent_id]=np.array(start,dtype=float)
            if kind=='ground':
                self.controllers[agent_id]=DifferentialController(wheel_radius=.24,wheel_base=.6284,
                    max_speed=.35 if self.surface_map else .65,tolerance=.04 if self.surface_map else .3)
            else:
                self.controllers[agent_id]=FlightController(.0282)
                body=RigidPrim(prim_paths_expr=path+'/body',name=agent_id+'_body')
                self.world.scene.add(body);self.bodies[agent_id]=body
        # Visible task marker: semantic verification/arrival, not a fake transported human.
        self.target_position=np.array(scenario.get('object_position',[0,0,.04]),dtype=float)
        target=UsdGeom.Cylinder.Define(self.stage,'/World/TaskMarker');target.CreateRadiusAttr(.22);target.CreateHeightAttr(.06)
        UsdGeom.Xformable(target).AddTranslateOp().Set(Gf.Vec3d(*self.target_position))
        UsdShade.MaterialBindingAPI.Apply(target.GetPrim()).Bind(self._materials['target'])
        self.camera=Camera('/World/Cameras/Overview',resolution=tuple(scenario.get('resolution',[1280,720])))
        self.inspection_camera=None
        self.sensor_camera=None;self.sensor_actor=None
        from .view_camera import OrbitCamera
        self.orbit=OrbitCamera(scenario.get('camera_eye',[5,-7,5]),scenario.get('camera_target',[0,0,.5]))
        self.follow_cameras={a:Camera(f'/World/Cameras/{a}',resolution=tuple(scenario.get('follow_resolution',[640,360]))) for a in scenario.get('follow_camera_agents',list(self.robots)) if a in self.robots}
        from .stage_audit import audit_import
        self.import_audit=audit_import(self)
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
        self._update_cameras()
        for _ in range(8):self.tick()
        self._startup_phase('场景已就绪',ready=True)
        print('[v8] physical robots ready',list(self.robots),flush=True)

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
            else:route=self.surface_map.plan(current[:2],p[:2],kind=self.kinds[agent_id],actor=agent_id)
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
        self.paths[agent_id]=[];self.targets[agent_id]=np.array(self.state(agent_id)['position'])

    def _control(self):
        states={a:self.state(a) for a in self.robots}
        for a,robot in self.robots.items():
            s=states[a]
            dimensions=2 if self.kinds[a]=='ground' else 3
            if self.paths.get(a) and np.linalg.norm(np.array(s['position'])[:dimensions]-self.targets[a][:dimensions])<(.04 if dimensions==2 else .12):
                self.targets[a]=self.paths[a].pop(0)
            if self.kinds[a]=='ground':
                self.controllers[a].speed=.35 if self.surface_map else .65
                if self.paths.get(a):
                    direction=self.targets[a][:2]-np.array(s['position'][:2]);following=self.paths[a][0][:2]-self.targets[a][:2]
                    denominator=np.linalg.norm(direction)*np.linalg.norm(following)
                    if np.linalg.norm(direction)<.5 and denominator>1e-8 and direction@following/denominator<.8:self.controllers[a].speed=.18
                rates=self.controllers[a].command(s['position'],yaw_from_quaternion(s['orientation']),self.targets[a])
                direction=self.targets[a][:2]-np.array(s['position'][:2]);norm=np.linalg.norm(direction)
                if norm>.04:
                    for b,peer in states.items():
                        if b==a or self.kinds[b]!='ground':continue
                        delta=np.array(peer['position'][:2])-s['position'][:2];distance=np.linalg.norm(delta)
                        if distance<1.4 and delta@direction/norm>0.25:
                            rates=(0.,0.);self.peer_audit['yield_frames']+=1;break
                robot.apply_action(self._action_type(joint_velocities=np.array(rates),joint_indices=np.array(self.wheels[a])))
            else:
                force,torque=self.controllers[a].command(s['position'],s['orientation'],s['velocity'],s['angular_velocity'],self.targets[a])
                self.bodies[a].apply_forces_and_torques_at_pos(forces=force.astype('float32')[None],torques=torque.astype('float32')[None],is_global=False)

    def tick(self):
        for _ in range(4):
            self._control();self.world.step(render=False)
        self._update_cameras();self.world.render();self.frame+=1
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
        eye,target=sensor_camera_pose(state,camera_mode,nadir=bool(self.scenario.get('aerial_camera_nadir')))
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
