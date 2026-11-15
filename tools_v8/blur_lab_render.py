"""Independent gsplat rendering of untouched PLY at frozen source-frame cameras."""
import argparse,json,time
from pathlib import Path
import numpy as np
from PIL import Image
from tools_v8.audit_crossfly_assets import header


def render(ply,manifest,output,depth=False):
    import torch
    from gsplat import rasterization
    cfg=json.loads(Path(manifest).read_text());out=Path(output);out.mkdir(parents=True,exist_ok=False)
    count,dtype,offset=header(ply);d=np.memmap(ply,dtype=dtype,mode='r',offset=offset,shape=(count,))
    device='cuda:1';tensor=lambda a:torch.as_tensor(np.array(a,copy=True),dtype=torch.float32,device=device)
    means=tensor(np.column_stack([d[k] for k in ('x','y','z')]));quats=tensor(np.column_stack([d[f'rot_{i}'] for i in range(4)]))
    scales=tensor(np.exp(np.column_stack([d[f'scale_{i}'] for i in range(3)])))
    opacity=tensor(1/(1+np.exp(-np.clip(d['opacity'],-50,50))))
    rest=sorted([n for n in d.dtype.names if n.startswith('f_rest_')],key=lambda n:int(n.split('_')[-1]))
    sh=np.zeros((count,1+len(rest)//3,3),np.float32);sh[:,0,:]=np.column_stack([d[f'f_dc_{i}'] for i in range(3)])
    if rest:sh[:,1:,:]=np.column_stack([d[n] for n in rest]).reshape(count,3,-1).transpose(0,2,1)
    colors=tensor(sh);degree=int(np.sqrt(sh.shape[1])-1);torch.cuda.reset_peak_memory_stats(1);started=time.perf_counter()
    with torch.no_grad():
        for view in cfg['views']:
            rgb,alpha,_=rasterization(means,quats,scales,opacity,colors,tensor([view['source_world_to_camera_opencv']]),tensor([view['intrinsics']]),
                *view['resolution'],near_plane=.01/cfg['alignment']['scale'],far_plane=10000/cfg['alignment']['scale'],sh_degree=degree,
                backgrounds=torch.zeros((1,3),device=device),packed=False,rasterize_mode='classic',render_mode='RGB+ED' if depth else 'RGB')
            Image.fromarray(np.clip(rgb[0,...,:3].cpu().numpy()*255,0,255).astype(np.uint8)).save(out/(view['id']+'.png'))
            if depth:np.save(out/(view['id']+'_expected_depth.npy'),rgb[0,...,3].cpu().numpy())
            np.save(out/(view['id']+'_alpha.npy'),alpha[0].cpu().numpy());print('INDEPENDENT_RENDER',view['id'],flush=True)
    (out/'render_manifest.json').write_text(json.dumps({'source_ply':ply,'gaussians':count,'sh_degree':degree,'renderer':'gsplat 1.5.3 classic',
        'views':cfg['views'],'wall_seconds':time.perf_counter()-started,'peak_vram_bytes':torch.cuda.max_memory_allocated(1),
        'real_ground_truth':False,'source_parameters_modified':False,'expected_depth_saved':depth,'depth_units':'source PLY units; synthetic expected depth, not sensor GT'},indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--ply',required=True);p.add_argument('--manifest',required=True);p.add_argument('--output',required=True);p.add_argument('--depth',action='store_true')
    a=p.parse_args();render(a.ply,a.manifest,a.output,a.depth)
