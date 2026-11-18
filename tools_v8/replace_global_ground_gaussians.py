"""Replace only shared-ground Gaussian support, retaining the global scene."""
import argparse
import json
from pathlib import Path
import subprocess
import numpy as np
from scipy.spatial import cKDTree
from closed_loop_v8.geometry import quaternion_matrix
from closed_loop_v8.full_scene import gaussian_world_sigma
from closed_loop_v8.factory_roads import replacement_margin


def run(ply,scene,output,index_path=None):
    config_path=Path(scene).resolve();cfg=json.loads(config_path.read_text());out=Path(output).resolve();out.mkdir(parents=True,exist_ok=False)
    vertical_margin=replacement_margin(cfg)
    with Path(ply).open('rb') as f:
        lines=[];fields=[];count=None
        for _ in range(1000):
            line=f.readline().decode('ascii');lines.append(line);tokens=line.split()
            if tokens[:2]==['element','vertex']:count=int(tokens[2])
            if tokens[:1]==['property']:
                if tokens[1]!='float':raise ValueError('requires float Gaussian PLY vertex fields')
                fields.append((tokens[2],'<f4'))
            if line.strip()=='end_header':break
        offset=f.tell()
    data=np.memmap(ply,dtype=np.dtype(fields),mode='r',offset=offset,shape=(count,))
    mesh=np.load(cfg['terrain_npz']);vertices=mesh['vertices'];tree=cKDTree(vertices[:,:2])
    nav=np.load(cfg['navigation_map']);step=float(nav['step']);bounds=cfg['bounds'];margin=max(bounds[1]-bounds[0],bounds[3]-bounds[2])*.03
    r=quaternion_matrix(cfg['scene_orientation']);s=cfg['scene_scale'];t=np.array(cfg['scene_translation'])
    # Limit only extreme, scene-sized support. Ordinary walls, trees and roofs
    # remain Gaussian visuals, with a separate conservative collision atlas.
    maximum_sigma=max(bounds[1]-bounds[0],bounds[3]-bounds[2])*.1
    height_bounds=None
    if index_path:
        index=json.loads(Path(index_path).read_text());sample=np.load(Path(index_path).parent/'sample.npz');support=sample['xyz'][sample['qualified']]
        limits=np.percentile(support[:,2],[.1,99.9])*s;pad=max(1.5,float(np.ptp(limits))*.1)
        height_bounds=[float(limits[0]-pad),float(limits[1]+pad)]
        maximum_sigma=min(maximum_sigma,index['tile_width_source']*s*.1)
    keep=np.ones(count,bool);removed_ground=0;removed_background=0;low_opacity_count=0
    for start in range(0,count,100000):
        d=data[start:start+100000];p=np.column_stack([d[k] for k in ('x','y','z')])@r.T*s+t
        sig=gaussian_world_sigma(np.column_stack([d[f'scale_{i}'] for i in range(3)]),np.column_stack([d[f'rot_{i}'] for i in range(4)]),r,s)
        finite=np.isfinite(p).all(axis=1)&np.isfinite(sig).all(axis=1)
        distance,index=tree.query(np.where(np.isfinite(p[:,:2]),p[:,:2],1e10),workers=4)
        overlaps=(distance<=3*np.linalg.norm(sig[:,:2],axis=1)+step*.72)&(np.abs(p[:,2]-vertices[index,2])<=3*sig[:,2]+vertical_margin)
        outside=(p[:,0]<bounds[0]-margin)|(p[:,0]>bounds[1]+margin)|(p[:,1]<bounds[2]-margin)|(p[:,1]>bounds[3]+margin)
        alpha=1/(1+np.exp(-np.clip(d['opacity'],-50,50)));low_opacity=alpha<.01
        if height_bounds:outside |= (p[:,2]<height_bounds[0])|(p[:,2]>height_bounds[1])
        background=(~finite)|outside|(np.max(sig,axis=1)>maximum_sigma)|low_opacity
        low_opacity_count+=int(low_opacity.sum())
        keep[start:start+len(d)]=~(overlaps|background);removed_ground+=int((overlaps&~background).sum());removed_background+=int(background.sum())
    filtered=out/'global_ground_replaced.ply';remaining=int(keep.sum())
    if remaining<count*.25:raise ValueError('global replacement rejected: would erase most scene Gaussians')
    with filtered.open('wb') as f:
        for line in lines:
            if line.startswith('element vertex '):line=f'element vertex {remaining}\n'
            f.write(line.encode('ascii'))
        for start in range(0,count,100000):f.write(data[start:start+100000][keep[start:start+100000]].tobytes())
    asset=out/'global_ground_replaced.usdz'
    audit={'method':'anisotropic 3-sigma overlap with shared ground vertices','original_count':count,'retained':remaining,
           'removed_ground_support':removed_ground,'removed_outside_or_extreme_support':removed_background,'bounds_world':bounds,
           'background_margin_m':margin,'maximum_sigma_m':maximum_sigma,'source_ply_preserved':str(ply),
           'height_envelope_m':height_bounds,'minimum_opacity':.01,'low_opacity_count':low_opacity_count,'ground_replacement_margin_m':vertical_margin,
           'note':'Ground replacement and visual extent filtering; obstacle geometry remains an approximation'}
    (out/'replacement_audit.json').write_text(json.dumps(audit,indent=2));print('GLOBAL_GROUND_FILTERED',json.dumps(audit),flush=True)
    subprocess.run(['/home/dataset-assist-0/runtime/nurec-export/bin/python','-m','threedgrut.export.scripts.transcode',str(filtered),'-o',str(asset),'--format','nurec','--no-usd-validate'],cwd='/home/dataset-assist-0/tools/3dgrut',check=True)
    cfg['scene_usd']=str(asset);cfg['gaussian_activity_exclusion']=audit;cfg['require_nurec']=True
    temporary=config_path.with_suffix('.tmp.json');temporary.write_text(json.dumps(cfg,indent=2));temporary.replace(config_path)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--ply',required=True);p.add_argument('--scene',required=True);p.add_argument('--output',required=True);p.add_argument('--index')
    a=p.parse_args();run(a.ply,a.scene,a.output,a.index)
