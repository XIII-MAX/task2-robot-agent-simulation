"""Remove Gaussian support overlapping the visible collision mesh; preserve inputs."""
import argparse
import json
from pathlib import Path
import subprocess
import numpy as np
from closed_loop_v8.geometry import quaternion_matrix


def run(ply,scene,output):
    config_path=Path(scene).resolve();cfg=json.loads(config_path.read_text());out=Path(output).resolve();out.mkdir(parents=True,exist_ok=False)
    with Path(ply).open('rb') as f:
        lines=[];fields=[];count=None
        for _ in range(1000):
            line=f.readline().decode('ascii');lines.append(line);tokens=line.split()
            if tokens[:2]==['element','vertex']:count=int(tokens[2])
            if tokens[:1]==['property']:
                if tokens[1]!='float':raise ValueError('Gaussian crop currently requires float vertex attributes')
                fields.append((tokens[2],'<f4'))
            if line.strip()=='end_header':break
        offset=f.tell()
    data=np.memmap(ply,dtype=np.dtype(fields),mode='r',offset=offset,shape=(count,));keep=np.ones(count,dtype=bool)
    bounds=cfg['bounds'];r=quaternion_matrix(cfg['scene_orientation']);s=cfg['scene_scale'];t=np.array(cfg['scene_translation'])
    for start in range(0,count,200000):
        d=data[start:start+200000];p=np.column_stack([d[k] for k in ('x','y','z')])@r.T*s+t
        radius=np.exp(np.maximum.reduce([d[k] for k in ('scale_0','scale_1','scale_2')]))*s*3
        dx=np.maximum.reduce([bounds[0]-p[:,0],p[:,0]-bounds[1],np.zeros(len(p))]);dy=np.maximum.reduce([bounds[2]-p[:,1],p[:,1]-bounds[3],np.zeros(len(p))])
        keep[start:start+len(d)]=(dx*dx+dy*dy)>radius*radius
    filtered=out/'outside_activity.ply';remaining=int(keep.sum())
    with filtered.open('wb') as f:
        for line in lines:
            if line.startswith('element vertex '):line=f'element vertex {remaining}\n'
            f.write(line.encode('ascii'))
        for start in range(0,count,200000):f.write(data[start:start+200000][keep[start:start+200000]].tobytes())
    asset=out/'outside_activity.usdz'
    subprocess.run(['/home/dataset-assist-0/runtime/nurec-export/bin/python','-m','threedgrut.export.scripts.transcode',str(filtered),'-o',str(asset),'--format','nurec','--no-usd-validate'],cwd='/home/dataset-assist-0/tools/3dgrut',check=True)
    cfg['scene_usd']=str(asset);cfg['gaussian_activity_exclusion']={'bounds_world':bounds,'support_radius_sigma':3,'removed':count-remaining,'original_count':count}
    config_path.write_text(json.dumps(cfg,indent=2));(out/'crop_audit.json').write_text(json.dumps(cfg['gaussian_activity_exclusion'],indent=2))
    print('GAUSSIAN_ACTIVITY_REPLACED',json.dumps(cfg['gaussian_activity_exclusion']),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--ply',required=True);p.add_argument('--scene',required=True);p.add_argument('--output',required=True);a=p.parse_args();run(a.ply,a.scene,a.output)
