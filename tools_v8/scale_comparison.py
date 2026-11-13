"""Read-only scale candidates with metre-sized USD reference geometry.

No candidate is a surveyed calibration. Production assets/config remain unchanged.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from closed_loop_v8.geometry import camera_quaternion,quaternion_matrix
from closed_loop_v8.isaac_adapter import IsaacAdapter
from tools_v8.prepare_scene import prepare


def render_candidate(scale,output):
    out=Path(output);out.mkdir(parents=True,exist_ok=True)
    prepare(str(out),scale)
    cfg=json.loads((out/'scene001_demo.json').read_text())
    cfg['scene_usd']='/home/dataset-assist-0/datasets/derived/scene001_nurec/scene001.usdz'
    factor=scale/5.
    terrain=np.load(cfg['terrain_npz'])['vertices']
    anchor_xy=np.array(cfg['sectors']['G2'][:2],dtype=float)
    surface_index=np.argmin(np.sum((terrain[:,:2]-anchor_xy)**2,axis=1))
    floor=float(terrain[surface_index,2])
    # The camera anchor must co-scale in all three axes, including the robot's
    # source-origin clearance. Physical reference bodies use separate anchors.
    anchor=np.array([anchor_xy[0],anchor_xy[1],floor+.250943615*factor])
    cfg['starts']={'G1':anchor.tolist(),'U1':(anchor+np.array([-.65,.1,1.15])).tolist()}
    cfg['object_position']=[100,100,-10]
    cfg['camera_eye']=(anchor+np.array([-4.8,-6.,5.5])*factor).tolist()
    cfg['camera_target']=(anchor+np.array([0,.5,.7])*factor).tolist()
    cfg['resolution']=[1280,960]
    adapter=IsaacAdapter(cfg,out)
    try:
        from pxr import UsdGeom,UsdShade,Sdf,Gf,Usd,UsdPhysics
        stage=adapter.stage
        materials={}
        for name,color in [('human',(.95,.35,.055)),('ruler',(.02,.32,.8)),('tick',(1.,.68,.08))]:
            m=UsdShade.Material.Define(stage,f'/World/ScaleMaterials/{name}')
            s=UsdShade.Shader.Define(stage,f'/World/ScaleMaterials/{name}/Surface')
            s.CreateIdAttr('UsdPreviewSurface');s.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(color)
            s.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.7)
            m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(),'surface');materials[name]=m
        # Keep a genuinely static, upright copy of the exact robot asset for metrology.
        # Hide the dynamic smoke actor; no physics state is represented as a measurement.
        UsdGeom.Imageable(stage.GetPrimAtPath('/World/Robots/G1')).MakeInvisible()
        UsdGeom.Imageable(stage.GetPrimAtPath('/World/Robots/U1')).MakeInvisible()
        # Road samples in the scale-5 world frame, verified against the rendered
        # image. Co-scale each foot independently to retain identical road spots.
        # Gaussian means approximate surfaces; these are visual anchors, not survey data.
        robot_foot=np.array([-3.911,5.504,-1.409])*factor
        robot_anchor=robot_foot+np.array([0,0,.250943615])
        static_robot=stage.DefinePrim('/World/ScaleCarter','Xform')
        static_robot.GetReferences().AddReference('/home/dataset-assist-0/assets/derived_robot_models/carter/carter_v1.usd')
        static_xform=UsdGeom.Xformable(static_robot);static_xform.ClearXformOpOrder()
        static_xform.AddTransformOp(opSuffix='auditPose').Set(Gf.Matrix4d().SetTranslate(Gf.Vec3d(*robot_anchor)))
        for child in Usd.PrimRange(static_robot):
            if child.HasAPI(UsdPhysics.ArticulationRootAPI):child.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            if child.HasAPI(UsdPhysics.RigidBodyAPI):UsdPhysics.RigidBodyAPI(child).GetRigidBodyEnabledAttr().Set(False)
            if child.HasAPI(UsdPhysics.CollisionAPI):UsdPhysics.CollisionAPI(child).GetCollisionEnabledAttr().Set(False)
            if child.IsA(UsdPhysics.Joint):UsdPhysics.Joint(child).GetJointEnabledAttr().Set(False)
        foot=np.array([-3.658,5.621,-1.436])*factor
        root=UsdGeom.Xform.Define(stage,'/World/ScaleHuman')
        UsdGeom.Xformable(root).AddTranslateOp().Set(Gf.Vec3d(*foot))
        def cube(path,position,size,material):
            shape=UsdGeom.Cube.Define(stage,path);shape.CreateSizeAttr(1)
            xf=UsdGeom.Xformable(shape);xf.AddTranslateOp().Set(Gf.Vec3d(*map(float,position)));xf.AddScaleOp().Set(Gf.Vec3f(*map(float,size)))
            UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(materials[material]);return shape
        def sphere(path,position,radius):
            shape=UsdGeom.Sphere.Define(stage,path);shape.CreateRadiusAttr(radius)
            UsdGeom.Xformable(shape).AddTranslateOp().Set(Gf.Vec3d(*position))
            UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(materials['human']);return shape
        # Exact full height: head centre1.64 + radius0.11 =1.75m.
        cube('/World/ScaleHuman/LeftFoot',[-.105,-.025,.035],[.13,.24,.07],'human')
        cube('/World/ScaleHuman/RightFoot',[.105,-.025,.035],[.13,.24,.07],'human')
        cube('/World/ScaleHuman/LeftLeg',[-.105,0,.42],[.13,.15,.72],'human')
        cube('/World/ScaleHuman/RightLeg',[.105,0,.42],[.13,.15,.72],'human')
        cube('/World/ScaleHuman/Hips',[0,0,.84],[.34,.19,.2],'human')
        cube('/World/ScaleHuman/Torso',[0,0,1.18],[.4,.22,.5],'human')
        cube('/World/ScaleHuman/LeftArm',[-.25,0,1.08],[.09,.12,.6],'human')
        cube('/World/ScaleHuman/RightArm',[.25,0,1.08],[.09,.12,.6],'human')
        cube('/World/ScaleHuman/Neck',[0,0,1.48],[.1,.1,.1],'human')
        sphere('/World/ScaleHuman/Head',[0,0,1.64],.11)
        ruler=np.array([-3.493,5.647,-1.531])*factor
        cube('/World/ScaleRuler/Pole',ruler+[0,0,1.25],[.025,.025,2.5],'ruler')
        for index in range(26):
            width=.24 if index%5==0 else .11
            cube(f'/World/ScaleRuler/Tick{index}',ruler+[width/2,0,index*.1],[width,.025,.015],'tick' if index%5==0 else 'ruler')
        for _ in range(8):adapter.world.render()
        cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render'])
        human_box=cache.ComputeWorldBound(root.GetPrim()).ComputeAlignedBox()
        height=human_box.GetSize()[2]
        assert abs(height-1.75)<1e-5,('wrong human reference height',height)
        robot=cache.ComputeWorldBound(static_robot).ComputeAlignedBox()
        assert abs(robot.GetSize()[2]-.662846209)<1e-5,('robot asset was rescaled',robot.GetSize())
        adapter.capture(out/'context.png')
        cfg['camera_eye']=(anchor+np.array([-3.,-4.,4.5])*factor).tolist()
        cfg['camera_target']=(anchor+np.array([.4,.25,.9])*factor).tolist()
        adapter.camera.set_world_pose(position=np.array(cfg['camera_eye']),orientation=camera_quaternion(cfg['camera_eye'],cfg['camera_target']),camera_axes='usd')
        for _ in range(4):adapter.world.render()
        adapter.capture(out/'close.png')
        info={'candidate_scale':scale,'metric_calibrated':False,'human_height_m':height,
              'carter_source_dimensions_m':[.671504529,.626287322,.662846209],
              'carter_world_aabb_m':list(robot.GetSize()),'ruler_height_m':2.5,
              'view_note':'camera and source scene co-scale; robot and reference dimensions stay metric',
              'human_foot':foot.tolist(),'robot_foot':robot_foot.tolist(),'ruler_foot':ruler.tolist(),
              'placement_note':'approximate road Gaussian means; not a measured road surface',
              'camera_eye':cfg['camera_eye'],'camera_target':cfg['camera_target']}
        (out/'audit.json').write_text(json.dumps(info,indent=2))
        print('SCALE_REFERENCE_PASSED',json.dumps(info),flush=True)
    except BaseException as exc:
        import traceback
        traceback.print_exc();(out/'failure.json').write_text(json.dumps({'error':str(exc)}));raise
    finally:adapter.close()


def compose(root,output,font):
    root=Path(root);image=Image.new('RGB',(1920,1190),(11,18,27));draw=ImageDraw.Draw(image)
    fonts={size:ImageFont.truetype(font,size) for size in (19,22,25,32)}
    draw.text((24,16),'场景与机器人比例对照',font=fonts[32],fill=(235,240,245))
    draw.text((24,66),'橙色人体 1.75m · 蓝色标尺 2.5m · Carter 高约0.66m；人体与机器人尺寸三图完全相同',font=fonts[22],fill=(164,187,207))
    scales=[5,20,30]
    reference=json.loads((root/'scale_05'/'audit.json').read_text())
    for index,scale in enumerate(scales):
        folder=root/f'scale_{scale:02d}';audit=json.loads((folder/'audit.json').read_text())
        assert not (folder/'failure.json').exists() and abs(audit['human_height_m']-1.75)<1e-5
        assert np.allclose(audit['carter_world_aabb_m'],reference['carter_world_aabb_m'],atol=1e-6)
        assert np.allclose(np.array(audit['camera_eye'])/scale,np.array(reference['camera_eye'])/5,atol=1e-5)
        assert np.allclose(np.array(audit['camera_target'])/scale,np.array(reference['camera_target'])/5,atol=1e-5)
        x=index*640
        labels=['A  当前版本','B  机器人相对大小为当前的1/4','C  机器人相对大小为当前的1/6']
        draw.text((x+20,115),labels[index],font=fonts[25],fill=(238,195,98))
        panel=Image.open(folder/'close.png').convert('RGB').resize((632,474),Image.Resampling.LANCZOS)
        image.paste(panel,(x+4,161))
        draw.text((x+20,648),'道路局部放大（三档裁剪范围相同）',font=fonts[19],fill=(154,178,199))
        context=Image.open(folder/'close.png').convert('RGB').crop((240,330,880,810)).resize((632,474),Image.Resampling.LANCZOS)
        image.paste(context,(x+4,681))
    draw.text((24,1163),'三档均为比例候选，尚未标定；请依据人与门窗、道路、建筑的关系选择更合理的一档。',font=fonts[19],fill=(164,187,207))
    image.save(output)
    print('COMPARISON_SAVED',output,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--scale',type=float);p.add_argument('--output',required=True)
    p.add_argument('--compose',action='store_true');p.add_argument('--font',default='/home/dataset-assist-0/runtime/video-tools/msyh.ttc')
    a=p.parse_args()
    if a.compose:compose(a.output,str(Path(a.output)/'scale_comparison.png'),a.font)
    else:render_candidate(a.scale,a.output)
