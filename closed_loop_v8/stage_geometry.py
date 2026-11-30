"""Mount the accepted reconstruction and shared scene collision meshes."""

import hashlib
from pathlib import Path

import numpy as np

from .physical_contract import static_points


def mount_stage_geometry(stage, scenario, bind_physics, origin_world=None):
    from isaacsim.core.utils.stage import add_reference_to_stage
    from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics, UsdShade, Vt

    origin = np.zeros(3) if origin_world is None else np.asarray(origin_world, dtype=float)
    scene_path=scenario.get('scene_usd')
    nurec_volumes=0
    if scene_path:
        if not Path(scene_path).is_file():raise FileNotFoundError(scene_path)
        scene=add_reference_to_stage(scene_path,'/World/Reconstruction')
        xf=UsdGeom.Xformable(scene);xf.ClearXformOpOrder()
        translation = np.asarray(scenario.get('scene_translation', [0, 0, 0])) - origin
        xf.AddTranslateOp().Set(Gf.Vec3d(*translation))
        q=scenario.get('scene_orientation',[.70710678,-.70710678,0,0])
        xf.AddOrientOp().Set(Gf.Quatf(float(q[0]),Gf.Vec3f(*map(float,q[1:]))))
        xf.AddScaleOp().Set(Gf.Vec3f(float(scenario.get('scene_scale',1))))
        for child in stage.Traverse():
            if str(child.GetPath()).startswith('/World/Reconstruction/') and child.GetTypeName()=='Volume':
                if child.GetAttribute('omni:nurec:isNuRecVolume').Get():nurec_volumes+=1
                if 'scene_crop_min' in scenario:
                    child.GetAttribute('omni:nurec:crop:minBounds').Set(Gf.Vec3f(*scenario['scene_crop_min']))
                    child.GetAttribute('omni:nurec:crop:maxBounds').Set(Gf.Vec3f(*scenario['scene_crop_max']))
        if scenario.get('require_nurec'):
            resolved=[a.Get() for child in stage.Traverse() if str(child.GetPath()).startswith('/World/Reconstruction/')
                      and child.GetTypeName()=='OmniNuRecFieldAsset' for a in child.GetAttributes() if a.GetName()=='filePath']
            if not nurec_volumes or not resolved or not all(p.resolvedPath for p in resolved):
                raise RuntimeError('mission NuRec Volume/field asset unresolved')
    terrain=scenario.get('terrain_npz')
    if terrain:
        data=np.load(terrain);mesh=UsdGeom.Mesh.Define(stage,'/World/Collision/Terrain')
        points = static_points(data['vertices'], scenario, 'terrain') - origin
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)))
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
                baked=UsdShade.Material.Define(stage,'/World/TexturedGroundMaterial')
                shader=UsdShade.Shader.Define(stage,'/World/TexturedGroundMaterial/Surface');shader.CreateIdAttr('UsdPreviewSurface')
                reader=UsdShade.Shader.Define(stage,'/World/TexturedGroundMaterial/UV');reader.CreateIdAttr('UsdPrimvarReader_float2')
                reader.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st');reader.CreateOutput('result',Sdf.ValueTypeNames.Float2)
                texture=UsdShade.Shader.Define(stage,'/World/TexturedGroundMaterial/Texture');texture.CreateIdAttr('UsdUVTexture')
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
                    baked=UsdShade.Material.Define(stage,'/World/BakedGroundMaterial')
                    shader=UsdShade.Shader.Define(stage,'/World/BakedGroundMaterial/Surface');shader.CreateIdAttr('UsdPreviewSurface')
                    reader=UsdShade.Shader.Define(stage,'/World/BakedGroundMaterial/Color');reader.CreateIdAttr('UsdPrimvarReader_float3')
                    reader.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('displayColor')
                    reader.CreateOutput('result',Sdf.ValueTypeNames.Float3)
                    shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set((0.,0.,0.))
                    shader.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(reader.ConnectableAPI(),'result')
                    baked.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(baked)
        else:UsdGeom.Imageable(mesh).MakeInvisible()
        bind_physics(mesh.GetPrim())
    if scenario.get('obstacle_mesh_npz'):
        data=np.load(scenario['obstacle_mesh_npz']);mesh=UsdGeom.Mesh.Define(stage,'/World/Collision/SceneObstacles')
        points = static_points(data['vertices'], scenario, 'obstacles') - origin
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)));mesh.CreateFaceVertexCountsAttr([3]*len(data['faces']))
        mesh.CreateFaceVertexIndicesAttr(data['faces'].ravel().tolist());mesh.CreateSubdivisionSchemeAttr('none')
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim());UsdGeom.Imageable(mesh).MakeInvisible();bind_physics(mesh.GetPrim())
        UsdPhysics.CollisionAPI(mesh).CreateCollisionEnabledAttr(True)
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('none')
        PhysxSchema.PhysxCollisionAPI.Apply(mesh.GetPrim()).CreateRestOffsetAttr(0.)
    for name, asset in scenario.get('source_object_colliders', {}).items():
        path = Path(asset['usd'])
        with path.open('rb') as stream:
            if hashlib.file_digest(stream, 'sha256').hexdigest() != asset['sha256']:
                raise ValueError(f'invalid source collider digest for {name}')
        root = add_reference_to_stage(str(path), f'/World/SourceObjects/{name}')
        if np.any(origin):
            xform = UsdGeom.Xformable(root)
            ops = xform.GetOrderedXformOps()
            shift = xform.AddTranslateOp(opSuffix='sceneOrigin')
            shift.Set(Gf.Vec3d(*(-origin)))
            xform.SetXformOpOrder([shift, *ops])
        UsdGeom.Imageable(root).MakeInvisible()
    return nurec_volumes
