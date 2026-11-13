"""Inspect raw PLY metadata and sampled XYZ without treating Gaussians as surfaces."""
import argparse
import json
from pathlib import Path
import numpy as np


def inspect(path):
    types={'float':'<f4','float32':'<f4','double':'<f8','uchar':'u1','uint8':'u1','int':'<i4','uint':'<u4'}
    header=[];properties=[];count=None;faces=0;element=None
    with Path(path).open('rb') as f:
        for _ in range(1000):
            line=f.readline().decode('ascii').strip();header.append(line);parts=line.split()
            if parts[:1]==['element']:
                element=parts[1]
                if element=='vertex':count=int(parts[2])
                if element=='face':faces=int(parts[2])
            if parts[:1]==['property'] and element=='vertex':
                if parts[1] not in types:raise ValueError('unsupported vertex property type')
                properties.append((parts[2],types[parts[1]]))
            if line=='end_header':break
        else:raise ValueError('PLY header did not terminate')
        offset=f.tell()
    if 'format binary_little_endian 1.0' not in header or count is None:raise ValueError('this inspector requires binary little-endian vertices')
    data=np.memmap(path,dtype=np.dtype(properties),mode='r',offset=offset,shape=(count,))
    step=max(1,int(np.ceil(count/200000)));xyz=np.column_stack([data[k][::step] for k in ('x','y','z')]);xyz=xyz[np.isfinite(xyz).all(axis=1)]
    names=[k for k,_ in properties]
    return {'path':str(path),'vertex_count':count,'face_count':faces,'properties':names,'format':'binary_little_endian',
            'classification':'3DGS' if all(k in names for k in ('opacity','scale_0','rot_0','f_dc_0')) else 'point_or_mesh',
            'sample_count':len(xyz),'sample_min':xyz.min(axis=0).tolist(),'sample_max':xyz.max(axis=0).tolist(),
            'p01_p99_extent':(np.percentile(xyz,99,axis=0)-np.percentile(xyz,1,axis=0)).tolist(),
            'metric_evidence':'none supplied; coordinate bounds do not establish metres','header':header}


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('ply');p.add_argument('--output',required=True);a=p.parse_args()
    result=inspect(a.ply);Path(a.output).write_text(json.dumps(result,indent=2),encoding='utf-8');print(json.dumps({k:result[k] for k in ('classification','vertex_count','face_count','sample_min','sample_max')}))
