"""Render an exact one-world-metre ruler next to an unscaled source robot."""
import argparse,json,traceback
from pathlib import Path
import numpy as np
import trimesh
from closed_loop_v8.geometry import camera_quaternion
from closed_loop_v8.physical_contract import static_points


def capture(config,output):
    cfg=json.loads(Path(config).read_text());out=Path(output);out.mkdir(parents=True,exist_ok=False)
    from closed_loop_v8.isaac_adapter import IsaacAdapter
    adapter=None
    try:
        adapter=IsaacAdapter(cfg,out)
        from pxr import UsdGeom,UsdShade,Sdf,Gf
        p=np.array(adapter.state('G1')['position']);target=p+[0,0,.2]
        with np.load(cfg['terrain_npz']) as data:
            mesh=trimesh.Trimesh(static_points(data['vertices'],cfg,'terrain'),data['faces'],process=False)
        xy=p[:2]+[.85,0];hits,_,_=mesh.ray.intersects_location([[*xy,100]],[[0,0,-1]],multiple_hits=False)
        if not len(hits):raise ValueError('no source ground for scale ruler')
        origin=hits[0]
        material=UsdShade.Material.Define(adapter.stage,'/World/ReferenceMaterial')
        shader=UsdShade.Shader.Define(adapter.stage,'/World/ReferenceMaterial/Surface');shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set((.02,.8,.9))
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
        def bar(name,center,size):
            prim=UsdGeom.Cube.Define(adapter.stage,'/World/ScaleReference/'+name);prim.CreateSizeAttr(1.)
            xf=UsdGeom.Xformable(prim);xf.AddTranslateOp().Set(Gf.Vec3d(*map(float,center)));xf.AddScaleOp().Set(Gf.Vec3f(*map(float,size)))
            UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(material)
        bar('OneMetre',origin+[0,0,.5],[.025,.025,1.])
        for i in range(11):bar('Tick'+str(i),origin+[.035,0,i*.1],[.09 if i%5==0 else .05,.025,.008])
        eye=p+[2.8,3.7,1.5]
        adapter.camera.set_world_pose(position=eye,orientation=camera_quaternion(eye,target),camera_axes='usd')
        for _ in range(15):adapter.world.render()
        adapter.capture(out/'robot_size_reference.png')
        (out/'reference.json').write_text(json.dumps({'length_world_m':1.,'tick_spacing_world_m':.1,'origin_world':origin.tolist(),
            'robot_count':len(adapter.robots),'robot_scale':1.,'model_requests':0,
            'note':'synthetic world-unit ruler; not a real surveyed scene reference'},indent=2))
    except BaseException as exc:
        traceback.print_exc();(out/'failure.json').write_text(json.dumps({'error':str(exc)}));raise
    finally:
        if adapter is not None:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();capture(a.config,a.output)
