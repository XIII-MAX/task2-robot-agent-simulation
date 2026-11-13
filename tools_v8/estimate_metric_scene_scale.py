"""Low-confidence learned metric-depth prior when no semantic rulers exist."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from PIL import Image


def run(index_path,capture,model_path,output,reference_index=None):
    import torch
    from transformers import AutoImageProcessor,AutoModelForDepthEstimation
    index=json.loads(Path(index_path).read_text());root=Path(capture)
    weights=Path(model_path)/'model.safetensors'
    digest=hashlib.sha256(weights.read_bytes()).hexdigest()
    if digest!='ad065c77a7421ca55159a1f0db9433397a607690f2d76bb8a6fc54b1be7a3124':raise ValueError('metric checkpoint hash mismatch')
    processor=AutoImageProcessor.from_pretrained(model_path,local_files_only=True)
    model=AutoModelForDepthEstimation.from_pretrained(model_path,local_files_only=True).to('cuda:1').eval()
    def metric_image(image):
        inputs={k:v.to('cuda:1') for k,v in processor(images=image,return_tensors='pt').items()}
        with torch.inference_mode():prediction=model(**inputs).predicted_depth
        return torch.nn.functional.interpolate(prediction[:,None],size=(image.height,image.width),mode='bilinear',align_corners=False)[0,0].cpu().numpy()
    tiles=sorted(index['tiles'],key=lambda t:-t['point_count']);tiles=tiles[:24:2]
    records=[]
    for tile in tiles:
        p=root/tile['tile_id'];meta=json.loads((p/'capture.json').read_text());image=Image.open(p/'view_4.png').convert('RGB')
        metric=metric_image(image)
        surface=np.load(p/'surface_2.npz');xyz=surface['xyz'];valid=surface['valid'];eye=np.array(meta['views'][4]['eye']);rotation=np.array(meta['views'][4]['rotation'])
        normalized=-((xyz-eye)@rotation[:,2]);x0,x1,y0,y1=meta['roi_xy']
        mask=valid&(normalized>.1)&(metric>1)&(metric<75)&(xyz[:,:,0]>x0)&(xyz[:,:,0]<x1)&(xyz[:,:,1]>y0)&(xyz[:,:,1]<y1)
        values=(metric/np.maximum(normalized,.01))[mask]
        if len(values)<1000:continue
        value=float(np.median(values));spread=float(np.median(np.abs(values-value))/value)
        records.append({'tile_id':tile['tile_id'],'scale':value,'relative_pixel_mad':spread,'matched_pixels':int(mask.sum())})
        print('METRIC_DEPTH_SCALE_PRIOR',json.dumps(records[-1]),flush=True)
    if len(records)<4:raise ValueError('not enough independent views for learned metric prior')
    values=np.array([r['scale'] for r in records]);median=float(np.median(values));mad=float(np.median(np.abs(values-median))/median)
    if mad>.4:raise ValueError('learned metric priors disagree across scene tiles')
    calibration=None;raw_median=median
    if reference_index:
        ref=json.loads(Path(reference_index).read_text());ref_root=Path(ref['capture']);ref_meta=json.loads((ref_root/'capture.json').read_text());reference_objects=ref['scale_evidence']['objects'];measurements=[]
        for pair,view in [(2,4),(3,6)]:
            image=Image.open(ref_root/f'view_{view}.png').convert('RGB');metric=metric_image(image);surface=np.load(ref_root/f'surface_{pair}.npz');xyz=surface['xyz']
            normalized=-((xyz-np.array(ref_meta['views'][view]['eye']))@np.array(ref_meta['views'][view]['rotation'])[:,2])
            for i,obj in enumerate(reference_objects):
                center=np.array(obj['center_source']);mask=surface['valid']&(normalized>.1)&(np.linalg.norm(xyz[:,:,:2]-center[:2],axis=2)<obj['width_source']*.4)
                if mask.sum()<100:continue
                model_scale=float(np.median((metric/np.maximum(normalized,.01))[mask]));semantic=4.5/obj['length_source']
                measurements.append({'object':i,'view':view,'model_scale':model_scale,'semantic_scale':semantic,'gain':semantic/model_scale})
        grouped=[np.median([r['gain'] for r in measurements if r['object']==i]) for i in range(len(reference_objects)) if any(r['object']==i for r in measurements)]
        if len(grouped)<3:raise ValueError('metric prior reference calibration has fewer than3 independent objects')
        grouped=np.asarray(grouped);gain=float(np.median(grouped));relative_mad=float(np.median(np.abs(grouped-gain))/gain)
        if relative_mad>.3:raise ValueError('reference metric correction is inconsistent')
        median*=gain
        calibration={'reference_source_sha256':ref['source_ply_sha256'],'reference_method':ref['scale_evidence']['method'],
                     'gain':gain,'relative_gain_mad':relative_mad,'measurements':measurements,'independent_objects':len(grouped)}
    uncertainty=max(.6,2*mad)
    result={'status':'estimated' if calibration else 'unvalidated_prior','scale':median,'interval':[median*(1-uncertainty),median*(1+uncertainty)],
            'metric_calibrated':False,'confidence':'low','relative_uncertainty':uncertainty,
            'method':'Depth Anything V2 metric outdoor learned prior / RGB stereo normalized geometry',
            'domain_warning':'trained on synthetic driving data; aerial Gaussian views are outside validated domain; not measured metric calibration',
            'model_source':'depth-anything/Depth-Anything-V2-Metric-Outdoor-Small-hf','model_sha256':digest,'views':records,
            'raw_unvalidated_scale':raw_median,'reference_calibration':calibration,
            'transfer_warning':'Calibration transferred from semantic vehicle priors in another Gaussian scene; large unvalidated domain uncertainty remains'}
    Path(output).write_text(json.dumps(result,indent=2));print('METRIC_SCALE_EVIDENCE',json.dumps(result),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--index',required=True);p.add_argument('--capture',required=True);p.add_argument('--model',required=True);p.add_argument('--output',required=True);p.add_argument('--reference-index');a=p.parse_args();run(a.index,a.capture,a.model,a.output,a.reference_index)
