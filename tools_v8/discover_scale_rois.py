"""Find small vehicles in tiled render pyramids, then request closer stereo views."""
import argparse
import json
import os
from pathlib import Path
import sys
import cv2
import numpy as np
from closed_loop_v8.scale_references import merge_proposals


def run(index_path,capture,output):
    index=json.loads(Path(index_path).read_text());root=Path(capture);out=Path(output);out.mkdir(parents=True,exist_ok=False)
    sys.path.insert(0,'/home/dataset-assist-0/runtime/scene-tools/python');os.environ['YOLO_CONFIG_DIR']='/home/dataset-assist-0/runtime/scene-tools'
    from ultralytics import YOLO
    models=[(YOLO('/home/dataset-assist-0/runtime/scene-tools/yolo11n-seg.pt'),False),(YOLO('/home/dataset-assist-0/runtime/scene-tools/yolo11n-obb.pt'),True)]
    proposals=[];processed=[]
    for tile in sorted(index['tiles'],key=lambda t:-t['point_count']):
        folder=root/tile['tile_id'];meta=json.loads((folder/'capture.json').read_text());k=np.array(meta['intrinsics'])
        for pair in (0,2):
            view=meta['pairs'][pair][0];image=cv2.imread(str(folder/meta['views'][view]['image']));surface=np.load(folder/f'surface_{pair}.npz')
            xyz=surface['xyz'];valid=surface['valid'];windows=[];origins=[]
            for y in range(0,image.shape[0]-511,256):
                for x in range(0,image.shape[1]-511,256):windows.append(image[y:y+512,x:x+512]);origins.append((x,y))
            for model,obb in models:
                results=model.predict(windows,conf=.16 if not obb else .23,imgsz=1280,device=1,verbose=False)
                for result,(x,y) in zip(results,origins):
                    boxes=result.obb if obb else result.boxes
                    for box in boxes:
                        name=result.names[int(box.cls.item())]
                        if name not in ('car','small vehicle','small-vehicle','small_vehicle'):continue
                        corners=box.xyxyxyxy.cpu().numpy().reshape(-1,2) if obb else np.array([[box.xyxy[0,0].item(),box.xyxy[0,1].item()],[box.xyxy[0,2].item(),box.xyxy[0,1].item()],[box.xyxy[0,2].item(),box.xyxy[0,3].item()],[box.xyxy[0,0].item(),box.xyxy[0,3].item()]])
                        corners+=np.array([x,y]);mask=np.zeros(valid.shape,np.uint8);cv2.fillPoly(mask,[corners.astype(np.int32)],1)
                        points=xyz[mask.astype(bool)&valid];points=points[np.isfinite(points).all(axis=1)]
                        if len(points)<5:continue
                        center=np.median(points,axis=0);eye=np.array(meta['views'][view]['eye']);rotation=np.array(meta['views'][view]['rotation']);depth=-((center-eye)@rotation[:,2])
                        pixel_sides=np.linalg.norm(np.roll(corners,-1,axis=0)-corners,axis=1)
                        length=float(max(pixel_sides)*depth/k[0,0]);width=float(min(pixel_sides)*depth/k[0,0])
                        if not .004<length<.3 or width<=0 or not 1.2<length/width<4:continue
                        proposals.append({'center_source':center.tolist(),'length_source':length,'width_source':width,'confidence':float(box.conf.item()),
                                          'tile_id':tile['tile_id'],'view':view,'box_pixels':corners.tolist(),'category':name,'proposal_only':True})
        processed.append(tile['tile_id']);print('SCALE_DISCOVERY_TILE',len(processed),len(index['tiles']),'proposals',len(proposals),flush=True)
        (out/'progress.json').write_text(json.dumps({'processed':processed,'proposals':proposals},indent=2))
    unique=merge_proposals(proposals)[:24];tiles=[]
    for i,p in enumerate(unique):
        center=np.array(p['center_source']);width=float(np.clip(p['length_source']*9,.12,.55));xy=center[:2]
        tiles.append({'tile_id':f'ref_{i:03d}','origin':(xy-width/2).tolist(),'width':width,'center':xy.tolist(),'point_count':int(p['confidence']*1000),
                      'z_low':float(center[2]-.015),'z_median':float(center[2]),'proposal':p})
    if not tiles:raise ValueError('no vehicle proposals found for closer same-scene observation')
    bounds=[min(t['origin'][0] for t in tiles),max(t['origin'][0]+t['width'] for t in tiles),min(t['origin'][1] for t in tiles),max(t['origin'][1]+t['width'] for t in tiles)]
    result=dict(index,tiles=tiles,bounds_source=bounds,purpose='same-scene scale reference refinement; proposals are not accepted measurements')
    (out/'reference_index.json').write_text(json.dumps(result,indent=2));(out/'proposals.json').write_text(json.dumps(unique,indent=2))
    print('SCALE_REFERENCE_ROIS_READY',len(tiles),str(out/'reference_index.json'),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--index',required=True);p.add_argument('--capture',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();run(a.index,a.capture,a.output)
