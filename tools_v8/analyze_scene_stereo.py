"""Experimental RGB stereo geometry and independent semantic scale evidence."""
import argparse
import json
import os
from pathlib import Path
import sys
import cv2
import numpy as np
from closed_loop_v8.scale_references import merge_proposals

_MODEL_CACHE={}


def stereo_points(left,right,k,baseline,eye,rotation=None):
    gray=lambda x:cv2.cvtColor(x,cv2.COLOR_BGR2GRAY)
    settings=dict(numDisparities=192,blockSize=5,P1=8*25,P2=32*25,uniquenessRatio=8,
                  speckleWindowSize=100,speckleRange=2,disp12MaxDiff=1,mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    d=cv2.StereoSGBM_create(minDisparity=0,**settings).compute(gray(left),gray(right))/16.
    reverse=cv2.StereoSGBM_create(minDisparity=-191,**settings).compute(gray(right),gray(left))/16.
    v,u=np.indices(d.shape);ur=np.rint(u-d).astype(int);inside=(ur>=0)&(ur<d.shape[1])
    dr=reverse[v,np.clip(ur,0,d.shape[1]-1)]
    valid=inside&(d>1)&(d<190)&(np.abs(d+dr)<1.5)
    z=k[0,0]*baseline/np.maximum(d,.01)
    xyz=np.stack([(u-k[0,2])*z/k[0,0],-(v-k[1,2])*z/k[1,1],-z],axis=-1)
    if rotation is not None:xyz=xyz@np.asarray(rotation).T
    xyz+=eye
    xyz[~valid]=np.nan
    return xyz.astype('float32'),valid,d


def run(folder,weights,detection_size=1280):
    root=Path(folder);meta=json.loads((root/'capture.json').read_text());k=np.array(meta['intrinsics'])
    sys.path.insert(0,'/home/dataset-assist-0/runtime/scene-tools/python')
    os.environ.setdefault('YOLO_CONFIG_DIR','/home/dataset-assist-0/runtime/scene-tools')
    from ultralytics import YOLO
    aerial_weights='/home/dataset-assist-0/runtime/scene-tools/yolo11n-obb.pt'
    if weights not in _MODEL_CACHE:_MODEL_CACHE[weights]=YOLO(weights)
    if aerial_weights not in _MODEL_CACHE:_MODEL_CACHE[aerial_weights]=YOLO(aerial_weights)
    model,aerial=_MODEL_CACHE[weights],_MODEL_CACHE[aerial_weights];all_cars=[];views=[]
    device=os.environ.get('SCENE_VISION_DEVICE','cpu')
    for index,(l,r) in enumerate(meta['pairs']):
        left=cv2.imread(str(root/meta['views'][l]['image']));right=cv2.imread(str(root/meta['views'][r]['image']))
        xyz,valid,disparity=stereo_points(left,right,k,meta['baseline'],np.array(meta['views'][l]['eye']),meta['views'][l]['rotation'])
        cv2.imwrite(str(root/f'disparity_{index}.png'),cv2.applyColorMap(np.clip(disparity/192*255,0,255).astype('uint8'),cv2.COLORMAP_TURBO))
        result=model.predict(left,conf=.25,imgsz=detection_size,retina_masks=True,device=device,verbose=False)[0]
        cv2.imwrite(str(root/f'detections_{index}.jpg'),result.plot())
        excluded=np.zeros(valid.shape,dtype=bool);cars=[];polygons=[]
        for j,box in enumerate(result.boxes):
            mask=np.zeros(valid.shape,dtype='uint8')
            if result.masks is None:continue
            cv2.fillPoly(mask,[result.masks.xy[j].astype('int32')],1);excluded|=mask.astype(bool)
            if int(box.cls.item())!=2:continue
            polygons.append((f'seg-{j}',float(box.conf.item()),mask,'COCO car'))
        obb=aerial.predict(left,conf=.25,imgsz=detection_size,device=device,verbose=False)[0]
        cv2.imwrite(str(root/f'aerial_detections_{index}.jpg'),obb.plot())
        for j,box in enumerate(obb.obb):
            if obb.names[int(box.cls.item())] not in ('small vehicle','small-vehicle','small_vehicle'):continue
            mask=np.zeros(valid.shape,dtype='uint8');cv2.fillPoly(mask,[box.xyxyxyxy.cpu().numpy().reshape(-1,2).astype('int32')],1)
            excluded|=mask.astype(bool);polygons.append((f'obb-{j}',float(box.conf.item()),mask,'DOTA small vehicle'))
        for j,confidence,mask,category in polygons:
            inner=cv2.erode(mask,np.ones((3,3),dtype='uint8')).astype(bool)
            pts=xyz[inner&valid];pts=pts[np.isfinite(pts).all(axis=1)]
            coverage=len(pts)/max(1,int(inner.sum()))
            if len(pts)<200 or coverage<.5:continue
            med=np.median(pts[:,2]);pts=pts[np.abs(pts[:,2]-med)<.1]
            lo,hi=np.percentile(pts[:,:2],[2,98],axis=0);pts=pts[np.all((pts[:,:2]>=lo)&(pts[:,:2]<=hi),axis=1)]
            rect=cv2.minAreaRect(pts[:,:2].astype('float32'));length,width=sorted(rect[1],reverse=True)
            if width<=0 or not 1.4<length/width<3.5:continue
            car={'view_pair':index,'detection':j,'confidence':confidence,'category':category,'points':len(pts),'stereo_coverage':coverage,
                 'center_source':np.median(pts,axis=0).tolist(),'length_source':float(length),
                 'width_source':float(width),'scale_from_4_5m_length_prior':float(4.5/length)}
            cars.append(car);all_cars.append(car)
        np.savez_compressed(root/f'surface_{index}.npz',xyz=xyz,valid=valid,color=left,excluded=excluded)
        info={'pair':index,'stereo_valid_fraction':float(valid.mean()),'cars':cars,
              'height_percentiles_source':np.nanpercentile(xyz[:,:,2],[1,10,50,90,99]).tolist()}
        print('STEREO_GEOMETRY',json.dumps(info),flush=True);views.append(info)
    unique=merge_proposals(all_cars)
    scales=[x['scale_from_4_5m_length_prior'] for x in unique]
    report={'method':'vehicle category length prior with RGB stereo geometry','metric_calibrated':False,
            'source_ply_sha256':meta.get('source_ply_sha256'),'detection_size':detection_size,
            'prior_length_m':4.5,'prior_relative_uncertainty':.2,'views':views,'independent_cars':unique,
            'candidate_scale':float(np.median(scales)) if scales else None,
            'relative_mad':float(np.median(np.abs(scales-np.median(scales)))/np.median(scales)) if scales else None}
    (root/'auto_geometry_report.json').write_text(json.dumps(report,indent=2));print('AUTO_GEOMETRY_REPORT',json.dumps({k:v for k,v in report.items() if k!='views'}),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--capture',required=True);p.add_argument('--weights',default='/home/dataset-assist-0/runtime/scene-tools/yolo11n-seg.pt');p.add_argument('--detection-size',type=int,default=1280)
    a=p.parse_args();run(a.capture,a.weights,a.detection_size)
