"""Resume public GSFixer artifacts with GET and verify the frozen Hub manifest."""
import argparse,concurrent.futures,hashlib,json,subprocess,time
from pathlib import Path

MODEL='goldoak1421/gsfixer-base'
REVISION='10da3bf12c1c299d559a85572601f17054dd4d2a'
FILES=['model_index.json','scheduler/scheduler_config.json','text_encoder/config.json','text_encoder/model.fp16.safetensors',
    'tokenizer/merges.txt','tokenizer/special_tokens_map.json','tokenizer/tokenizer_config.json','tokenizer/vocab.json',
    'unet/config.json','unet/diffusion_pytorch_model.safetensors','vae/config.json','vae/diffusion_pytorch_model.fp16.safetensors']


def sha256(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(8*1024*1024),b''):h.update(b)
    return h.hexdigest()


def download(tree_path,output,endpoint='https://huggingface.co'):
    if endpoint not in ('https://huggingface.co','https://hf-mirror.com'):raise ValueError('unsupported public model endpoint')
    root=Path(output).resolve();root.mkdir(parents=True,exist_ok=True)
    # A failed recheck must not leave an obsolete success marker behind.
    (root/'download_manifest.json').unlink(missing_ok=True)
    tree=json.loads(Path(tree_path).read_text());entries={e['path']:e for e in tree if e['type']=='file'}
    started=time.perf_counter();completed=[]
    def fetch(name):
        e=entries[name];target=root/name;target.parent.mkdir(parents=True,exist_ok=True)
        # Hub/Xet caches may preallocate sparse files. Resume only this tool's
        # canonical GET output, never infer a downloaded prefix from cache size.
        size=target.stat().st_size if target.exists() else 0
        if size!=e['size']:
            url=f'{endpoint}/{MODEL}/resolve/{REVISION}/{name}?download=true&resume={size}'
            args=['curl','-fLsS','--retry','3','--connect-timeout','15','--max-time','1800','--continue-at','-',url,'-o',str(target)]
            code=subprocess.run(args,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode
            if code:raise RuntimeError(f'{name}: public artifact GET failed (curl {code})')
        if target.stat().st_size!=e['size']:raise ValueError(name+': incomplete size')
        digest=sha256(target)
        if e.get('lfs') and digest!=e['lfs']['oid']:raise ValueError(name+': SHA256 mismatch')
        if not e.get('lfs') and e.get('oid'):
            content=target.read_bytes();git_blob=hashlib.sha1(b'blob '+str(len(content)).encode()+b'\0'+content).hexdigest()
            if git_blob!=e['oid']:raise ValueError(name+': frozen Git blob mismatch')
        record={'path':name,'bytes':e['size'],'sha256':digest};print('MODEL_FILE_VERIFIED',name,flush=True);return record
    try:
        with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
            futures={pool.submit(fetch,n):n for n in FILES}
            for future in concurrent.futures.as_completed(futures):
                completed.append(future.result());(root/'download_progress.json').write_text(json.dumps({'verified':completed,'wall_seconds':time.perf_counter()-started}))
    finally:
        (root/'download_progress.json').write_text(json.dumps({'verified':completed,'wall_seconds':time.perf_counter()-started}))
    (root/'download_manifest.json').write_text(json.dumps({'model':MODEL,'revision':REVISION,'files':completed},indent=2))
    print('MODEL_DOWNLOAD_VERIFIED_COMPLETE',flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--tree',required=True);p.add_argument('--output',required=True);p.add_argument('--endpoint',default='https://huggingface.co');a=p.parse_args();download(a.tree,a.output,a.endpoint)
