"""Audit the composed stage before physics moves any robot links."""
import hashlib
from pathlib import Path
import numpy as np
from .physical_contract import environment_alignment,metric_status,static_points


def file_sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda:stream.read(8*1024*1024),b''):h.update(block)
    return h.hexdigest()


def audit_import(adapter):
    from pxr import Usd,UsdGeom,UsdPhysics
    stage=adapter.stage;cfg=adapter.scenario;cache=UsdGeom.XformCache();failures=[]
    unit=float(UsdGeom.GetStageMetersPerUnit(stage));up=str(UsdGeom.GetStageUpAxis(stage))
    if unit!=1. or up!='Z':failures.append('stage is not metre Z-up')
    def matrix(prim):return np.array(cache.GetLocalToWorldTransform(prim),float)
    def linear_scale(prim):return np.linalg.svd(matrix(prim)[:3,:3],compute_uv=False)
    alignment=environment_alignment(cfg);expected=np.eye(4)
    expected[:3,:3]=alignment.rotation.T*alignment.scale;expected[3,:3]=alignment.translation
    visual=stage.GetPrimAtPath('/World/Reconstruction');volumes=[]
    if visual.IsValid() and not np.allclose(matrix(visual),expected,atol=1e-5):failures.append('Gaussian root differs from declared Sim3')
    colliders=[]
    for prim in stage.Traverse():
        path=str(prim.GetPath())
        if prim.GetTypeName()=='Volume' and path.startswith('/World/Reconstruction/'):
            volumes.append({'path':path,'matrix_row_major':matrix(prim).tolist()})
            if not np.allclose(matrix(prim),expected,atol=1e-5):failures.append(path+': extra Gaussian transform')
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            material=UsdPhysics.MaterialAPI(stage.GetPrimAtPath('/World/PhysicsMaterial'))
            colliders.append({'path':path,'enabled':UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get(),
                'approximation':UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get() if prim.IsA(UsdGeom.Mesh) else None,
                'rigid_body':prim.HasAPI(UsdPhysics.RigidBodyAPI)})
    geometry=[]
    for key,name,frame in (('terrain_npz','Terrain','terrain'),('obstacle_mesh_npz','SceneObstacles','obstacles')):
        if not cfg.get(key):continue
        prim=stage.GetPrimAtPath('/World/Collision/'+name);mesh=UsdGeom.Mesh(prim)
        with np.load(cfg[key]) as data:
            points=np.asarray(mesh.GetPointsAttr().Get());target=static_points(data['vertices'],cfg,frame)
            faces=np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1,3)
            correct=np.allclose(points,target,atol=1e-5) and np.array_equal(faces,data['faces'])
        identity=np.allclose(matrix(prim),np.eye(4),atol=1e-7)
        if not correct or not identity:failures.append(name+': collision points transformed twice or differ from source contract')
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):failures.append(name+': static mesh has a free rigid body')
        geometry.append({'path':str(prim.GetPath()),'vertices':len(points),'triangles':len(faces),'world_geometry_matches_contract':bool(correct),
                         'parent_world_transform_identity':bool(identity),'declared_frame':cfg.get('coordinate_frames',{}).get(frame,'world')})
    bbox=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render','proxy']);sources={};robots={}
    for actor,path in adapter.robot_assets.items():
        if path not in sources:
            source=Usd.Stage.Open(path);root=source.GetDefaultPrim();source_bbox=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render','proxy'])
            source_range=source_bbox.ComputeUntransformedBound(root).ComputeAlignedRange();extent=source_range.GetSize()
            sources[path]={'sha256':file_sha(path),'meters_per_unit':float(UsdGeom.GetStageMetersPerUnit(source)),
                'up_axis':str(UsdGeom.GetStageUpAxis(source)),'extent_m':list(extent),
                'bounds_min_m':list(source_range.GetMin()),'bounds_max_m':list(source_range.GetMax()),
                'ground_contact_offset_m':float(-source_range.GetMin()[2]),
                'body_masses_kg':{str(p.GetPath()):float(UsdPhysics.MassAPI(p).GetMassAttr().Get() or 0.) for p in source.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)},
                'critical_links':{str(p.GetPath()):list(source_bbox.ComputeUntransformedBound(p).ComputeAlignedRange().GetSize())
                    for p in source.Traverse() if p.GetName() in ('chassis_link','left_wheel_link','right_wheel_link','body')}}
        spec=sources[path];prim=stage.GetPrimAtPath('/World/Robots/'+actor)
        extent=np.array(bbox.ComputeUntransformedBound(prim).ComputeAlignedRange().GetSize())
        scales=linear_scale(prim);same=np.allclose(extent,spec['extent_m'],rtol=1e-5,atol=1e-6)
        if not np.allclose(scales,1.,atol=1e-6) or not same or spec['meters_per_unit']!=1. or spec['up_axis']!='Z':
            failures.append(actor+': robot source units, composed dimensions or ancestor scale mismatch')
        links={}
        for source_path,source_extent in spec['critical_links'].items():
            relative=source_path.split('/',2)[2];link=stage.GetPrimAtPath(str(prim.GetPath())+'/'+relative)
            measured=np.array(bbox.ComputeUntransformedBound(link).ComputeAlignedRange().GetSize())
            if not np.allclose(measured,source_extent,rtol=1e-5,atol=1e-6):failures.append(actor+'/'+relative+': link dimensions changed')
            links[relative]={'extent_m':measured.tolist(),'source_extent_m':source_extent}
        robots[actor]={'source':path,'root_and_ancestor_scale':scales.tolist(),'extent_in_robot_frame_m':extent.tolist(),
                       'ground_contact_offset_m':spec['ground_contact_offset_m'],
                       'source_dimensions_preserved':bool(same),'critical_links':links}
    return {'stage_meters_per_unit':unit,'stage_up_axis':up,'environment_sim3':alignment.to_dict(),
        'coordinate_frames':cfg.get('coordinate_frames',{'visual':'source','terrain':'world','obstacles':'world','navigation':'world'}),
        'metric_scale_status':metric_status(cfg),'robot_size_status':'SOURCE_ASSET_GEOMETRY_PRESERVED' if not any('robot' in f or 'link dimensions' in f for f in failures) else 'FAIL',
        'physics_material':{'parameters':cfg.get('physics_material',{'static_friction':.8,'dynamic_friction':.65,'restitution':0.}),
                            'provenance':cfg.get('physics_material_provenance','simulation assumptions; not recovered from PLY')},
        'physics_scene_paths':[str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)],
        'nurec_volumes':volumes,'static_geometry':geometry,'colliders':colliders,'robot_sources':sources,'robots':robots,
        'import_invariants_passed':not failures,'failures':failures,
        'limitation':'static audit does not prove contact or real-world metric calibration'}
