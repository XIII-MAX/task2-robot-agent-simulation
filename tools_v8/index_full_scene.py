"""Automatically normalize and index every supported region of a Gaussian PLY."""
import argparse
import json
from pathlib import Path
import numpy as np
from closed_loop_v8.full_scene import infer_frame,make_tile_index
from closed_loop_v8.geometry import matrix_quaternion
from tools_v8.prepare_auto_scene import sha


def index(ply,visual,output,scene_id):
    out=Path(output);out.mkdir(parents=True,exist_ok=True)
    with Path(ply).open('rb') as f:
        fields=[];count=0
        for _ in range(1000):
            line=f.readline().decode().strip();tokens=line.split()
            if tokens[:2]==['element','vertex']:count=int(tokens[2])
            if tokens[:1]==['property']:
                if tokens[1]!='float':raise ValueError('expected Gaussian float properties')
                fields.append((tokens[2],'<f4'))
            if line=='end_header':break
        offset=f.tell()
    data=np.memmap(ply,dtype=np.dtype(fields),mode='r',offset=offset,shape=(count,));sample=data[::max(1,int(np.ceil(count/250000)))]
    xyz=np.c_[sample['x'],sample['y'],sample['z']].astype(float);alpha=1/(1+np.exp(-np.clip(sample['opacity'],-50,50)))
    sigma=np.exp(np.maximum.reduce([sample[k] for k in ['scale_0','scale_1','scale_2']]))
    qualified=np.isfinite(xyz).all(axis=1)&(alpha>.5)&(sigma<np.percentile(sigma,99))
    rotation,translation=infer_frame(xyz[qualified]);world=xyz@rotation.T+translation
    support=world[qualified];span=np.ptp(np.percentile(support,[5,95],axis=0),axis=0)
    width=float(max(span[:2])/8)
    tiles=make_tile_index(support,width,minimum_samples=80)
    rgb=np.clip(.5+.28209479177387814*np.c_[sample['f_dc_0'],sample['f_dc_1'],sample['f_dc_2']],0,1)
    np.savez_compressed(out/'sample.npz',xyz=world.astype('float32'),rgb=rgb.astype('float32'),qualified=qualified)
    centers=np.array([t['center'] for t in tiles]);extent=[float(min(t['origin'][0] for t in tiles)),float(max(t['origin'][0]+width for t in tiles)),
        float(min(t['origin'][1] for t in tiles)),float(max(t['origin'][1]+width for t in tiles))]
    result={'scene_id':scene_id,'source_ply':str(Path(ply).resolve()),'source_ply_sha256':sha(ply),'visual_usd':str(Path(visual).resolve()),
            'rotation':rotation.tolist(),'orientation':matrix_quaternion(rotation).tolist(),'translation_source':translation.tolist(),
            'scale':None,'metric_calibrated':False,'tile_width_source':width,'tiles':tiles,'bounds_source':extent,
            'input_gaussians':count,'sample_count':len(xyz),'qualified_sample_count':int(qualified.sum()),
            'unqualified_sample_count':int((~qualified).sum()),'qualification':'finite XYZ, opacity>0.5, maximum sigma below99th percentile',
            'up_sign_hint':'CityGaussian source negative Y; direction from robust PCA, not scene_001 rotation',
            'source_sample_bounds':np.stack([world.min(axis=0),world.max(axis=0)]).tolist()}
    (out/'full_scene_index.json').write_text(json.dumps(result,indent=2));print('FULL_SCENE_INDEX',json.dumps({k:v for k,v in result.items() if k not in ['tiles','rotation','orientation']}),flush=True);print('TILES',len(tiles),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--ply',required=True);p.add_argument('--visual',required=True);p.add_argument('--output',required=True);p.add_argument('--scene-id',required=True);a=p.parse_args();index(a.ply,a.visual,a.output,a.scene_id)
