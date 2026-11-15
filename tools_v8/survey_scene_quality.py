"""Rank safe deployment regions using four actual native camera views per region."""
import argparse,json
from pathlib import Path
import numpy as np
import cv2
from scipy import ndimage
from closed_loop_v8.isaac_adapter import IsaacAdapter
from closed_loop_v8.geometry import camera_quaternion


def survey(config,output):
    out=Path(output);out.mkdir(parents=True,exist_ok=False);cfg=json.loads(Path(config).read_text())
    with np.load(cfg['navigation_map']) as d:
        h=d['height'];origin=d['origin'];step=float(d['step']);safe=d['safe']&d['body_clear_safe']
        clearance=ndimage.distance_transform_edt(np.pad(safe,1))[1:-1,1:-1]*step
        mask=safe&(clearance>=max(.6,1.5*step));labels,n=ndimage.label(mask);choices=[]
        for label in range(1,n+1):
            cells=np.argwhere(labels==label)
            if len(cells)<12:continue
            choices.append((len(cells),cells[np.argmax(clearance[tuple(cells.T)])]))
        choices=sorted(choices,key=lambda x:x[0],reverse=True)[:25]
    cfg.update(starts={},sectors={},active_gpu=1,resolution=[480,270],render_aa=0,interactive_view=False,follow_camera_agents=[],require_surface_guard=False)
    adapter=IsaacAdapter(cfg,out);adapter.camera.set_focal_length(1.5);rows=[]
    try:
        for number,(size,cell) in enumerate(choices):
            p=np.r_[origin+cell*step,float(h[tuple(cell)])]
            for heading in range(4):
                angle=heading*np.pi/2;direction=np.array([np.cos(angle),np.sin(angle),0]);eye=p+direction*.18+[0,0,.29+.43];target=eye+direction+[0,0,-.12]
                adapter.camera.set_world_pose(position=eye,orientation=camera_quaternion(eye,target),camera_axes='usd')
                for _ in range(8 if not rows else 4):adapter.world.render()
                path=out/f'{number:02}_{heading}.png';adapter.capture(path)
                rgb=cv2.imread(str(path));gray=cv2.cvtColor(rgb,cv2.COLOR_BGR2GRAY).astype(np.float32)/255
                roi=gray[27:216];coarse=cv2.GaussianBlur(roi,(0,0),1.)
                fine=float(np.abs(roi-coarse).mean());contrast=float(np.percentile(roi,95)-np.percentile(roi,5))
                tiles=[roi[y:y+27,x:x+40] for y in range(0,189,27) for x in range(0,480,40)]
                textured=float(np.mean([np.std(t)>.035 for t in tiles]));score=fine*np.sqrt(max(contrast,0))*textured
                rows.append({'candidate':number,'component_cells':size,'cell':cell.tolist(),'position_world':p.tolist(),'heading_rad':float(angle),
                    'score':score,'texture_fraction':textured,'contrast':contrast,'image':str(path),
                    'camera_intrinsics':adapter.camera.get_intrinsics_matrix().tolist(),'camera_eye_world':eye.tolist(),
                    'source':'native hybrid scene; no generation; image-statistical ranking is not semantic accuracy'})
            (out/'quality.json').write_text(json.dumps(rows,indent=2));print('SURVEY',number,size,p.tolist(),flush=True)
    finally:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();survey(a.config,a.output)
