"""One-command, content-addressed scene preparation; never prompts for scale."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import numpy as np
from closed_loop_v8.scene_automation import cache_key


def sha(path):
    value=hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda:f.read(4*1024*1024),b''):value.update(chunk)
    return value.hexdigest()


def run(seed_config,source_ply,output,reuse_capture=None):
    project=Path(__file__).resolve().parents[1];base=Path(output).resolve();base.mkdir(parents=True,exist_ok=True)
    seed=json.loads(Path(seed_config).read_text());scale=seed['scene_scale']
    algorithm=['tools_v8/capture_scene_stereo.py','tools_v8/analyze_scene_stereo.py','tools_v8/build_surface_scene.py',
               'tools_v8/replace_local_gaussians.py','closed_loop_v8/scene_automation.py']
    params={'version':1,'representation':'shared_road_mesh_plus_peripheral_gaussians',
            'rotation':seed['scene_orientation'],'translation_source':(np.array(seed['scene_translation'])/scale).tolist(),
            'roi_source':(np.array(seed['bounds'])/scale).tolist(),
            'algorithm_sha256':{p:sha(project/p) for p in algorithm},
            'weights_sha256':{p:sha('/home/dataset-assist-0/runtime/scene-tools/'+p) for p in ['yolo11n-seg.pt','yolo11n-obb.pt']}}
    source_hash=sha(source_ply);key=cache_key(source_hash,params);index=base/'scene_index.json'
    if index.exists():
        cached=json.loads(index.read_text());cfg=Path(cached.get('scene_config',''))
        if cached.get('cache_key')==key and cfg.is_file():
            settings=json.loads(cfg.read_text())
            if all(Path(settings[p]).is_file() for p in ('scene_usd','terrain_npz','navigation_map')):
                print('AUTO_SCENE_CACHE_HIT',json.dumps(cached),flush=True);return cached
    suffix=0;work=base/key[:16]
    while work.exists():suffix+=1;work=base/(key[:16]+f'_{suffix}')
    work.mkdir()
    def command(module,*args):subprocess.run([sys.executable,'-u','-m',module,*map(str,args)],cwd=project,check=True)
    try:
        if reuse_capture:
            capture=Path(reuse_capture).resolve();meta=json.loads((capture/'capture.json').read_text())
            # Import only views captured from this immutable visual asset and
            # normalized frame. The asset must predate the capture metadata.
            asset=Path(seed['scene_usd']);norm=meta['normalized_scene']
            if Path(norm['scene_usd']).resolve()!=asset.resolve() or asset.stat().st_mtime>(capture/'capture.json').stat().st_mtime:
                raise ValueError('reused capture does not match the source visual asset')
            if not np.allclose(norm['scene_orientation'],seed['scene_orientation']) or not np.allclose(norm['scene_translation'],np.array(seed['scene_translation'])/scale):
                raise ValueError('reused capture frame mismatch')
        else:
            capture=work/'capture';command('tools_v8.capture_scene_stereo','--config',seed_config,'--output',capture)
        command('tools_v8.analyze_scene_stereo','--capture',capture)
        scene=work/'scene';command('tools_v8.build_surface_scene','--capture',capture,'--output',scene,'--shared-mesh','--require-auto-scale')
        command('tools_v8.replace_local_gaussians','--ply',source_ply,'--scene',scene/'scene001_demo.json','--output',work/'periphery')
        config=json.loads((scene/'scene001_demo.json').read_text());config['scene_cache_key']=key;config['source_ply_sha256']=source_hash
        (scene/'scene001_demo.json').write_text(json.dumps(config,indent=2))
        result={'cache_key':key,'source_ply_sha256':source_hash,'scene_config':str(scene/'scene001_demo.json'),
                'scale_evidence':config['scale_evidence'],'parameters':params,'capture':str(capture),
                'note':'Scale is an uncertain semantic estimate, not a measured metric calibration'}
        temporary=base/'scene_index.tmp.json';temporary.write_text(json.dumps(result,indent=2));temporary.replace(index)
        (work/'preparation.json').write_text(json.dumps(result,indent=2));print('AUTO_SCENE_READY',json.dumps(result),flush=True);return result
    except BaseException as exc:
        (work/'failure.json').write_text(json.dumps({'type':type(exc).__name__,'error':str(exc)}));raise


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--seed-config',required=True);p.add_argument('--source-ply',required=True);p.add_argument('--output',required=True);p.add_argument('--reuse-capture')
    a=p.parse_args();run(a.seed_config,a.source_ply,a.output,a.reuse_capture)
