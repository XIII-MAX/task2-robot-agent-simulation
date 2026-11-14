"""Offline native Gaussian renders; never imports agents or model credentials."""
import argparse
import faulthandler
import json
import time
import traceback
from pathlib import Path
import numpy as np
from closed_loop_v8.geometry import camera_quaternion
from closed_loop_v8.isaac_adapter import IsaacAdapter
from closed_loop_v8.presentation import activity_camera


class AuditAdapter(IsaacAdapter):
    """An empty scene needs no controller/physics settling ticks."""
    def __init__(self, *args):
        self.audit_initializing=True
        super().__init__(*args)
        self.audit_initializing=False

    def tick(self):
        if not self.audit_initializing:super().tick()


def capture(scene, variant, output, selected_views=None, aa_modes=(0,3), crop=False, asset=None):
    faulthandler.dump_traceback_later(90,repeat=True)
    out = Path(output)
    out.mkdir(parents=True, exist_ok=False)
    if scene == 'scene002':
        cfg = json.loads(Path('/home/dataset-assist-0/datasets/derived/scene002_scale_review/aligned_scene_01/scene_config.json').read_text())
        eye, target = activity_camera(cfg)
        p = np.array(cfg['starts']['G1'], dtype=float)
        views = [('activity', eye, target), ('near', (p+[-1.2,-1.4,2.4]).tolist(), (p+[0,0,.15]).tolist())]
        if variant == 'original':
            cfg['scene_usd'] = '/home/dataset-assist-0/datasets/derived/scene002_nurec/scene002.usdz'
            for key in list(cfg):
                if key.startswith(('terrain_', 'scene_crop_', 'gaussian_')) or key in ('navigation_map','obstacle_mesh_npz'):
                    cfg.pop(key)
    else:
        cfg = {'scene_usd':f'/home/dataset-assist-0/datasets/derived/crossfly_native/{scene}.usdz',
               'scene_scale':1., 'scene_orientation':[1.,0.,0.,0.], 'scene_translation':[0,0,0]}
        views = [('plaza',[0,5,1.7],[0,-5,1.7]),('overview',[0,-18,20],[0,0,1]), ('courtyard',[0,-10,5],[0,0,1.5]),
                 ('near',[0,-5,1.7],[0,2,1.7]), ('reverse',[0,10,5],[0,0,1.5])]
        if crop:
            mesh=json.loads(Path('/home/dataset-assist-0/task2-real-demo/runs/crossfly_quality_audit/asset_audit.json').read_text())[scene]
            cfg['scene_crop_min']=mesh['mesh_bounds'][0];cfg['scene_crop_max']=mesh['mesh_bounds'][1]
    if selected_views:
        views=[v for v in views if v[0] in selected_views]
        if not views:raise ValueError('no selected camera view')
    if asset:cfg['scene_usd']=str(Path(asset).resolve())
    cfg.update(starts={}, follow_camera_agents=[], require_nurec=True, floor_z=-1000,
               hide_ground=True, resolution=[1920,1080], render_aa=0,
               dynamic_boxes=[], collision_boxes=[], interactive_view=False,
               camera_eye=views[0][1], camera_target=views[0][2])
    adapter = AuditAdapter(cfg, out)
    print('ADAPTER_INITIALIZED',flush=True)
    try:
        from pxr import UsdGeom
        import carb
        UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/TaskMarker')).MakeInvisible()
        captures=[]
        for name, eye, target in views:
            adapter.camera.set_world_pose(position=np.array(eye,dtype=float),
                orientation=camera_quaternion(eye,target), camera_axes='usd')
            for aa in aa_modes:
                carb.settings.get_settings().set('/rtx/post/aa/op',aa)
                for frame in range(3 if aa==0 else 8):
                    print('RENDER',name,aa,frame,flush=True)
                    adapter.world.render()
                for _ in range(30):
                    try:
                        frame_rgb=adapter.rgb()
                        if frame_rgb.shape==(1080,1920,3):break
                    except RuntimeError:pass
                    adapter.world.render()
                else:raise RuntimeError('camera did not deliver a complete RGB frame')
                filename=f'{name}_aa{aa}.png'
                adapter.capture(out/filename)
                captures.append({'image':filename,'eye':eye,'target':target,'anti_aliasing':aa,
                                 'rgb_std':float(frame_rgb.std()),'unique_colors':int(len(np.unique(frame_rgb.reshape(-1,3)[::50],axis=0)))})
                print('CAPTURED',filename,flush=True)
        (out/'capture.json').write_text(json.dumps({'scene':scene,'variant':variant,'config':cfg,
            'views':captures,'model_requests':0,'physics_advanced_after_camera_change':False},indent=2))
    except BaseException as exc:
        traceback.print_exc()
        (out/'failure.json').write_text(json.dumps({'error':str(exc)}))
        raise
    finally:
        faulthandler.cancel_dump_traceback_later()
        adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--scene',choices=['scene002','yingzhouyuan','yinluyuan'],required=True)
    p.add_argument('--variant',choices=['original','processed'],default='original')
    p.add_argument('--output',required=True)
    p.add_argument('--views');p.add_argument('--aa',type=int,choices=[0,3]);p.add_argument('--crop',action='store_true')
    p.add_argument('--asset')
    a=p.parse_args();capture(a.scene,a.variant,a.output,a.views.split(',') if a.views else None,(a.aa,) if a.aa is not None else (0,3),a.crop,a.asset)
