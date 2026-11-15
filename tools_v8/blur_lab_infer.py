"""Run the official GSFix3D repair model on explicit synthetic condition views."""
import argparse,hashlib,json,sys,time
from pathlib import Path
import numpy as np
from PIL import Image


def infer(source,model,manifest,images,output,steps=4,resolution=768):
    import torch
    import cv2
    from diffusers import AutoencoderKL
    from transformers import CLIPTextModel
    source=Path(source);sys.path.insert(0,str(source));from marigold import MarigoldGSFixerPipeline
    model=Path(model);verified=json.loads((model/'download_manifest.json').read_text())
    if verified['revision']!='10da3bf12c1c299d559a85572601f17054dd4d2a':raise ValueError('unexpected model revision')
    cfg=json.loads(Path(manifest).read_text());out=Path(output);out.mkdir(parents=True,exist_ok=False)
    started=time.perf_counter();torch.cuda.set_device(1);torch.cuda.reset_peak_memory_stats(1)
    # Only weight variants change memory use; this remains the author's pipeline.
    vae=AutoencoderKL.from_pretrained(model,subfolder='vae',variant='fp16',torch_dtype=torch.float16,local_files_only=True)
    text=CLIPTextModel.from_pretrained(model,subfolder='text_encoder',variant='fp16',torch_dtype=torch.float16,local_files_only=True)
    pipe=MarigoldGSFixerPipeline.from_pretrained(model,vae=vae,text_encoder=text,torch_dtype=torch.float16,local_files_only=True).to('cuda:1')
    pipe.set_progress_bar_config(disable=True);records=[]
    for view in cfg['views']:
        if view['split']!='condition':continue
        image=Image.open(Path(images)/(view['id']+'.png')).convert('RGB');before=np.asarray(image).astype(np.float32)/255
        predictions=[]
        for seed in (0,1,2):
            t=time.perf_counter();generator=torch.Generator(device='cuda:1').manual_seed(seed)
            result=pipe(image,denoising_steps=steps,processing_res=resolution,batch_size=1,generator=generator,show_progress_bar=False)
            result.fixed_rgb.save(out/(view['id']+f'_seed{seed}.png'))
            after=np.asarray(result.fixed_rgb).astype(np.float32)/255;predictions.append(after)
            if not np.isfinite(after).all() or after.std()<.005:raise ValueError('degenerate diffusion output')
            records.append({'view':view['id'],'seed':seed,'source':'generated_unverified','condition':'untouched PLY synthetic render',
                'wall_seconds':time.perf_counter()-t,'mean_abs_change_to_input':float(np.mean(np.abs(after-before))),
                'laplacian_variance_input':float(cv2.Laplacian(cv2.cvtColor((before*255).astype(np.uint8),cv2.COLOR_RGB2GRAY),cv2.CV_64F).var()),
                'laplacian_variance_output':float(cv2.Laplacian(cv2.cvtColor((after*255).astype(np.uint8),cv2.COLOR_RGB2GRAY),cv2.CV_64F).var())})
            (out/'progress.json').write_text(json.dumps(records));print('GSFIXER_ACTUAL_INFERENCE',view['id'],seed,round(time.perf_counter()-t,2),flush=True)
        uncertainty=np.std(np.stack(predictions),axis=0);np.save(out/(view['id']+'_seed_std.npy'),uncertainty)
        Image.fromarray(np.clip(uncertainty.mean(axis=2)*255*4,0,255).astype(np.uint8)).save(out/(view['id']+'_uncertainty.png'))
    report={'method':'official GSFix3D single-condition MarigoldGSFixerPipeline','model':verified['model'],'revision':verified['revision'],
        'steps':steps,'processing_resolution':resolution,'seeds':[0,1,2],'records':records,'wall_seconds':time.perf_counter()-started,
        'peak_vram_bytes':torch.cuda.max_memory_allocated(1),'real_ground_truth_available':False,'fine_tuned_on_scene':False,
        'accuracy_psnr_ssim_lpips':None,'collision_geometry_changed':False,
        'limits':['synthetic PLY renders are not real reference photographs','sharpness is not reconstruction accuracy','image results alone are not a repaired 3DGS']}
    (out/'inference_manifest.json').write_text(json.dumps(report,indent=2));print('GSFIXER_INFERENCE_COMPLETE',flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--source',required=True);p.add_argument('--model',required=True);p.add_argument('--manifest',required=True);p.add_argument('--images',required=True);p.add_argument('--output',required=True);p.add_argument('--steps',type=int,default=4);p.add_argument('--resolution',type=int,default=768)
    a=p.parse_args();infer(a.source,a.model,a.manifest,a.images,a.output,a.steps,a.resolution)
