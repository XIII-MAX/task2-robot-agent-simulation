"""Experimental appearance-only ROI distillation; all Gaussian geometry is frozen."""
import argparse,hashlib,json,time
from pathlib import Path
import numpy as np
from PIL import Image
from tools_v8.audit_crossfly_assets import header
from closed_loop_v8.alignment import SceneAlignment


def geometry_hash(data):
    h=hashlib.sha256()
    for name in ('x','y','z','scale_0','scale_1','scale_2','rot_0','rot_1','rot_2','rot_3','opacity'):h.update(data[name].tobytes())
    return h.hexdigest()


def distill(ply,manifest,baseline,fixed,output,steps=60):
    import torch
    from gsplat import rasterization
    cfg=json.loads(Path(manifest).read_text());out=Path(output);out.mkdir(parents=True,exist_ok=False)
    count,dtype,offset=header(ply);data=np.memmap(ply,dtype=dtype,mode='r',offset=offset,shape=(count,))
    xyz=np.column_stack([data[n] for n in ('x','y','z')]);alignment=SceneAlignment.from_dict(cfg['alignment']);world=alignment.transform(xyz)
    # Freeze these world-space regions before observing generated outputs.
    boxes=cfg.get('roi_world_boxes',[{'id':'courtyard','bounds':[[180,-115,-5],[245,-50,25]]},
           {'id':'ground','bounds':[[265,218,-14],[295,246,2]]},
           {'id':'north','bounds':[[208,688,28],[250,726,55]]}])
    selected=np.zeros(count,bool)
    for box in boxes:
        low,high=np.array(box['bounds']);selected|=np.all((world>=low)&(world<=high),axis=1)
    ids=np.flatnonzero(selected)
    if not 1<=len(ids)<count:raise ValueError('invalid local ROI selection')
    device='cuda:1';tensor=lambda a:torch.as_tensor(np.array(a,copy=True),dtype=torch.float32,device=device)
    means=tensor(xyz);quats=tensor(np.column_stack([data[f'rot_{i}'] for i in range(4)]));scales=tensor(np.exp(np.column_stack([data[f'scale_{i}'] for i in range(3)])))
    opacity=tensor(1/(1+np.exp(-np.clip(data['opacity'],-50,50))))
    rest=sorted([n for n in data.dtype.names if n.startswith('f_rest_')],key=lambda n:int(n.split('_')[-1]))
    coeff=np.zeros((count,1+len(rest)//3,3),np.float32);coeff[:,0,:]=np.column_stack([data[f'f_dc_{i}'] for i in range(3)])
    if rest:coeff[:,1:,:]=np.column_stack([data[n] for n in rest]).reshape(count,3,-1).transpose(0,2,1)
    base=tensor(coeff);degree=int(np.sqrt(coeff.shape[1])-1);roi_ids=torch.as_tensor(ids,device=device)
    delta=torch.nn.Parameter(torch.zeros((len(ids),3),device=device));optimizer=torch.optim.Adam([delta],lr=.025)
    indicator=tensor(selected.astype(np.float32)[:,None]);cache={};train=[]
    def render(view,colors,sh_degree):
        return rasterization(means,quats,scales,opacity,colors,tensor([view['source_world_to_camera_opencv']]),tensor([view['intrinsics']]),
            *view['resolution'],near_plane=.01/alignment.scale,far_plane=10000/alignment.scale,sh_degree=sh_degree,
            packed=False,rasterize_mode='classic')[0][0]
    with torch.no_grad():
        for view in cfg['views']:
            if view['split']!='condition':continue
            original=tensor(np.asarray(Image.open(Path(baseline)/(view['id']+'.png')).convert('RGB'))/255.)
            generated=tensor(np.asarray(Image.open(Path(fixed)/(view['id']+'_seed0.png')).convert('RGB'))/255.)
            uncertainty=tensor(np.load(Path(fixed)/(view['id']+'_seed_std.npy'))).mean(dim=-1,keepdim=True)
            roi=render(view,indicator,None).clamp(0,1);weight=roi*torch.exp(-uncertainty/.05)
            cache[view['id']]={'original':original,'generated':generated,'roi':roi,'weight':weight};train.append(view)
    started=time.perf_counter();torch.cuda.reset_peak_memory_stats(1);history=[]
    for step in range(steps):
        view=train[step%len(train)];item=cache[view['id']];optimizer.zero_grad(set_to_none=True)
        dc=base[:,0,:].index_add(0,roi_ids,delta);colors=torch.cat([dc[:,None,:],base[:,1:,:]],dim=1)
        rgb=render(view,colors,degree)
        loss_generated=((rgb-item['generated']).abs()*item['weight']).sum()/(item['weight'].sum()*3+1e-6)
        loss_anchor=(rgb-item['original']).abs().mean();loss=loss_generated+.5*loss_anchor+.02*delta.square().mean()
        loss.backward();optimizer.step()
        with torch.no_grad():delta.clamp_(-.5,.5)
        if step%5==0:
            row={'step':step,'generated_loss':float(loss_generated),'anchor_loss':float(loss_anchor),'delta_rms':float(delta.square().mean().sqrt())};history.append(row)
            (out/'progress.json').write_text(json.dumps(history));print('ROI_DISTILL_STEP',json.dumps(row),flush=True)
    render_dir=out/'renders';render_dir.mkdir();metrics=[]
    with torch.no_grad():
        dc=base[:,0,:].index_add(0,roi_ids,delta);colors=torch.cat([dc[:,None,:],base[:,1:,:]],dim=1)
        for view in cfg['views']:
            rgb=render(view,colors,degree).clamp(0,1);image=np.clip(rgb.cpu().numpy()*255,0,255).astype(np.uint8);Image.fromarray(image).save(render_dir/(view['id']+'.png'))
            original=np.asarray(Image.open(Path(baseline)/(view['id']+'.png')).convert('RGB')).astype(float)/255
            change=np.abs(image.astype(float)/255-original)
            mask=render(view,indicator,None).cpu().numpy()[...,0]
            outside=mask<.001
            metrics.append({'view':view['id'],'split':view['split'],'mean_absolute_change_to_original_render':float(change.mean()),
                'outside_roi_change':float(change[outside].mean()) if outside.any() else None,'real_rgb_gt':False})
    original_geometry=geometry_hash(data);candidate=np.array(data,copy=True);updates=delta.detach().cpu().numpy()
    for i in range(3):candidate[f'f_dc_{i}'][ids]+=updates[:,i]
    assert geometry_hash(candidate)==original_geometry
    outside_ids=np.flatnonzero(~selected)
    assert all(np.array_equal(candidate[f'f_dc_{i}'][outside_ids],data[f'f_dc_{i}'][outside_ids]) for i in range(3))
    target=out/(cfg['scene_id'].replace('_','')+'_generated_appearance_UNVERIFIED.ply')
    with Path(ply).open('rb') as f:ply_header=f.read(offset)
    with target.open('wb') as f:f.write(ply_header);candidate.tofile(f)
    report={'method':'experimental GSFixer-guided ROI DC-color distillation, geometry frozen','output_ply':str(target),
        'gaussians':count,'roi_gaussians':len(ids),'roi_world_boxes':boxes,'steps':steps,'history':history,'views':metrics,
        'geometry_sha256_before':original_geometry,'geometry_sha256_after':geometry_hash(candidate),
        'unchanged_fields':['x/y/z','scales','rotations','opacity','higher-order SH','all DC coefficients outside ROI'],
        'real_reference_images_available':False,'factual_accuracy_verified':False,'production_assets_modified':False,
        'wall_seconds':time.perf_counter()-started,'peak_vram_bytes':torch.cuda.max_memory_allocated(1),
        'limits':['synthetic anchors are not real observations','fixed geometry restricts recoverable texture detail','candidate is generated/unverified; no collision update or automatic promotion']}
    (out/'distillation_manifest.json').write_text(json.dumps(report,indent=2));print('ROI_DISTILL_COMPLETE',str(target),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--ply',required=True);p.add_argument('--manifest',required=True);p.add_argument('--baseline',required=True);p.add_argument('--fixed',required=True);p.add_argument('--output',required=True);p.add_argument('--steps',type=int,default=60)
    a=p.parse_args();distill(a.ply,a.manifest,a.baseline,a.fixed,a.output,a.steps)
