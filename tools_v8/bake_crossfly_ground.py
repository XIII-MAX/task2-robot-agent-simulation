"""Bake actual native Gaussian RGB onto the unchanged collision ground UVs.

Low perspective tiles avoid baking the roof onto the floor. This runs no
agents, controllers, inference or web service.
"""
import argparse,json,traceback
from pathlib import Path
import numpy as np
from PIL import Image
from tools_v8.capture_quality_audit import AuditAdapter
import cv2


def bake(config,source_visual,output,size=4096,tiles=8,probe=False):
    cfg=json.loads(Path(config).read_text());out=Path(output);out.mkdir(parents=True,exist_ok=False)
    with np.load(cfg['terrain_npz']) as data:
        verts=data['vertices'];used=np.unique(data['faces']);low=verts[used,:2].min(axis=0);high=verts[used,:2].max(axis=0)
    source={'scene_usd':source_visual,'scene_orientation':cfg['scene_orientation'],'scene_scale':1.,'scene_translation':[0,0,0],
            'starts':{},'follow_camera_agents':[],'floor_z':-1000,'hide_ground':True,'render_aa':0,'require_nurec':True,
            'resolution':[1024,1024],'camera_eye':[0,5,1.7],'camera_target':[0,-5,1.7]}
    adapter=AuditAdapter(source,out)
    try:
        from pxr import UsdGeom
        UsdGeom.Imageable(adapter.stage.GetPrimAtPath('/World/TaskMarker')).MakeInvisible()
        # NuRec 5.1 does not reliably support orthographic render products.
        # Project each actual surface sample into a calibrated pinhole image.
        span=max(high-low)/tiles*1.5
        adapter.camera.set_focal_length(float(20.955*1.8/span/10))
        intrinsics=np.asarray(adapter.camera.get_intrinsics_matrix())
        nav=np.load(cfg['navigation_map']);height=nav['height'];origin=nav['origin'];step=float(nav['step'])
        atlas=np.zeros((size,size,3),np.uint8);records=[];n=size//tiles
        tiles_to_capture=[(i,j) for i in range(tiles) for j in range(tiles)]
        if probe:
            p=np.array(cfg['starts']['G1'][:2]);ij=np.clip(np.floor((p-low)/(high-low)*tiles).astype(int),0,tiles-1)
            tiles_to_capture=[tuple(map(int,ij))]
        for i,j in tiles_to_capture:
            xy=low+(np.array([i,j])+.5)*(high-low)/tiles
            eye=np.r_[xy,cfg['ground_reference_z']+1.8]
            adapter.camera.set_world_pose(position=eye,orientation=np.array([1.,0,0,0]),camera_axes='usd')
            for _ in range(8):adapter.world.render()
            for _ in range(20):
                try:
                    rgb=adapter.rgb()
                    if rgb.shape==(1024,1024,3):break
                except RuntimeError:pass
                adapter.world.render()
            else:raise RuntimeError('native camera returned no image')
            xs=low[0]+(np.arange(i*n,(i+1)*n)+.5)/size*(high[0]-low[0])
            ys=low[1]+(np.arange(j*n,(j+1)*n)+.5)/size*(high[1]-low[1])
            xx,yy=np.meshgrid(xs,ys[::-1]);xy=np.stack([xx,yy],axis=-1)
            cells=np.clip(np.rint((xy-origin)/step).astype(int),[0,0],np.array(height.shape)-1)
            zz=height[tuple(cells.transpose(2,0,1))];depth=eye[2]-zz
            u=(intrinsics[0,0]*(xx-eye[0])/depth+intrinsics[0,2]).astype(np.float32)
            v=(-intrinsics[1,1]*(yy-eye[1])/depth+intrinsics[1,2]).astype(np.float32)
            tile=cv2.remap(rgb,u,v,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
            atlas[(tiles-1-j)*n:(tiles-j)*n,i*n:(i+1)*n]=tile
            records.append({'tile':[i,j],'eye':eye.tolist(),'rgb_std':float(rgb.std())})
            if probe:
                Image.fromarray(rgb).save(out/'probe.png');Image.fromarray(tile).save(out/'probe_atlas_tile.png')
            print('NATIVE_BAKE',i,j,float(rgb.std()),flush=True)
        if not probe:Image.fromarray(atlas).save(out/'ground_native_atlas.png')
        (out/'bake.json').write_text(json.dumps({'source':source,'projection':'calibrated perspective onto ground samples','intrinsics':intrinsics.tolist(),'bounds':[low.tolist(),high.tolist()],
            'size':size,'tile_grid':tiles,'rendered_tiles':records,'model_requests':0},indent=2))
    except BaseException as exc:
        traceback.print_exc();(out/'failure.json').write_text(json.dumps({'error':str(exc)}));raise
    finally:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--source-visual',required=True)
    p.add_argument('--output',required=True);p.add_argument('--size',type=int,default=4096);p.add_argument('--tiles',type=int,default=8);p.add_argument('--probe',action='store_true')
    a=p.parse_args();bake(a.config,a.source_visual,a.output,a.size,a.tiles,a.probe)
