"""Content-addressed whole-scene preparation, ten-robot placement and evidence."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
from closed_loop_v8.scene_automation import cache_key
from closed_loop_v8.acceptance import validate_mission_assets
from closed_loop_v8.scale_references import require_scene_scale
from closed_loop_v8.scene_physics_import import check_receipt
from tools_v8.prepare_auto_scene import sha
from tools_v8.import_ply_scene import seal


ALGORITHMS=['closed_loop_v8/full_scene.py','closed_loop_v8/scene_automation.py','closed_loop_v8/isaac_adapter.py','tools_v8/prepare_full_scene.py',
    'tools_v8/index_full_scene.py','tools_v8/capture_full_scene.py','tools_v8/analyze_full_scene.py',
    'tools_v8/analyze_scene_stereo.py','tools_v8/estimate_metric_scene_scale.py',
    'tools_v8/build_full_scene.py','tools_v8/refine_full_scene.py','tools_v8/replace_global_ground_gaussians.py','tools_v8/gaussian_clearance.py',
    'closed_loop_v8/scale_references.py','tools_v8/rescale_full_scene.py',
    'closed_loop_v8/scene_physics_import.py','tools_v8/import_ply_scene.py','tools_v8/verify_ply_import_physics.py']


def verify_capture(index,capture):
    meta=json.loads(Path(index).read_text());root=Path(capture)
    for tile in meta['tiles']:
        record=json.loads((root/tile['tile_id']/'capture.json').read_text())
        if record['source_ply_sha256']!=meta['source_ply_sha256']:raise ValueError('capture/source mismatch')
        normalized=record['normalized_scene']
        if normalized['scene_orientation']!=meta['orientation'] or normalized['scene_translation']!=meta['translation_source']:
            raise ValueError('capture frame mismatch')
    analysis=json.loads((root/'full_analysis.json').read_text())
    expected={t['tile_id'] for t in meta['tiles']}
    if {r['tile_id'] for r in analysis['records'] if r['status']=='analyzed'}!=expected:raise ValueError('some indexed tiles lack valid analyses')
    return meta,analysis


def run(a):
    if a.robots<10:raise ValueError('this demonstration requires at least ten physical robots')
    project=Path(__file__).resolve().parents[1];base=Path(a.output).resolve();base.mkdir(parents=True,exist_ok=True)
    params={'version':3,'scale_policy':'reviewed_same_scene_references','robots':a.robots,'scene_id':a.scene_id,'step_m':a.step,
            'explicit_scale_evidence_sha256':sha(a.scale_evidence) if a.scale_evidence else None,
            'input_visual_sha256':sha(a.visual) if a.visual else None,
            'algorithm_sha256':{p:sha(project/p) for p in ALGORITHMS},
            'metric_model_sha256':sha(Path(a.metric_model)/'model.safetensors') if a.metric_model else None,
            'reference_index_sha256':sha(a.reference_index) if a.reference_index else None,
            'vision_weights_sha256':{p:sha('/home/dataset-assist-0/runtime/scene-tools/'+p) for p in ['yolo11n-seg.pt','yolo11n-obb.pt']}}
    source_hash=sha(a.source_ply);key=cache_key(source_hash,params);index=base/'scene_index.json';work=base/key[:16];work.mkdir(exist_ok=True)
    if index.is_file():
        old=json.loads(index.read_text())
        if old.get('cache_key')==key:
            config=Path(old['scene_config']);cfg=json.loads(config.read_text())
            if all(Path(p).is_file() and sha(p)==digest for p,digest in old['artifact_sha256'].items()):
                try:
                    check_receipt(old,config)
                except ValueError:
                    pass
                else:
                    validate_mission_assets(cfg);print('FULL_SCENE_CACHE_HIT',str(index),flush=True);return old
    def command(module,*args):
        print('PLY_IMPORT_STAGE',module.split('.')[-1],flush=True)
        with (work/(module.split('.')[-1]+'.log')).open('w') as log:
            subprocess.run([sys.executable,'-u','-m',module,*map(str,args)],cwd=project,stdout=log,stderr=subprocess.STDOUT,check=True)
    try:
        visual=Path(a.visual).resolve() if a.visual else work/'source_visual.usdz'
        if not visual.exists():
            if a.visual:raise ValueError('specified visual asset does not exist')
            print('PLY_IMPORT_STAGE source_transcode',flush=True)
            temporary=work/'source_visual.tmp.usdz'
            with (work/'source_transcode.log').open('w') as log:
                subprocess.run(['/home/dataset-assist-0/runtime/nurec-export/bin/python','-m','threedgrut.export.scripts.transcode',str(Path(a.source_ply).resolve()),
                                '-o',str(temporary),'--format','nurec','--no-usd-validate'],cwd='/home/dataset-assist-0/tools/3dgrut',stdout=log,stderr=subprocess.STDOUT,check=True)
            temporary.replace(visual)
        if a.adopt_config:
            if not a.reuse_root:raise ValueError('--adopt-config requires --reuse-root with complete source evidence')
            root=Path(a.reuse_root).resolve();config=Path(a.adopt_config).resolve()
            meta,analysis=verify_capture(root/'full_scene_index.json',root/'capture')
            if meta['source_ply_sha256']!=source_hash:raise ValueError('adopted scene source hash mismatch')
        else:
            root=work/'source'
            if not (root/'full_scene_index.json').exists():
                command('tools_v8.index_full_scene','--ply',a.source_ply,'--visual',visual,'--output',root,'--scene-id',a.scene_id)
            if not (root/'capture'/'capture_complete.json').exists():
                command('tools_v8.capture_full_scene','--index',root/'full_scene_index.json','--output',root/'capture',
                        '--gpu',getattr(a,'physics_gpu',0))
            command('tools_v8.analyze_full_scene','--index',root/'full_scene_index.json','--capture',root/'capture')
            meta,analysis=verify_capture(root/'full_scene_index.json',root/'capture')
            evidence=work/'scale_evidence.json'
            if not evidence.exists():
                if a.scale_evidence:
                    selected=json.loads(Path(a.scale_evidence).read_text());require_scene_scale(selected,source_hash);evidence.write_text(json.dumps(selected,indent=2))
                elif analysis['scale_evidence']['status']=='estimated':
                    require_scene_scale(analysis['scale_evidence'],source_hash);evidence.write_text(json.dumps(analysis['scale_evidence'],indent=2))
                else:
                    raise ValueError('NO_METRIC_REFERENCE: provide reviewed same-scene scale evidence; transferred metric-depth guesses cannot be used')
            raw=work/'atlas_raw';atlas=work/'atlas_surface';config=atlas/'scene_config.json'
            if not (raw/'coverage_report.json').exists():command('tools_v8.build_full_scene','--index',root/'full_scene_index.json','--capture',root/'capture','--scale-evidence',evidence,'--output',raw,'--robots',a.robots,'--step',a.step)
            if not (atlas/'coverage_report.json').exists():command('tools_v8.refine_full_scene','--source',raw,'--output',atlas,'--robots',a.robots,'--index',root/'full_scene_index.json')
            if not json.loads(config.read_text()).get('gaussian_activity_exclusion'):
                command('tools_v8.replace_global_ground_gaussians','--ply',a.source_ply,'--scene',config,'--output',work/'visual','--index',root/'full_scene_index.json')
            visual_cfg=json.loads(config.read_text());final_atlas=work/'atlas'
            if not (final_atlas/'coverage_report.json').exists():
                command('tools_v8.refine_full_scene','--source',raw,'--output',final_atlas,'--robots',a.robots,'--index',root/'full_scene_index.json',
                        '--gaussian-clearance-ply',work/'visual'/'global_ground_replaced.ply')
            config=final_atlas/'scene_config.json';final_cfg=json.loads(config.read_text())
            import numpy as np
            with np.load(visual_cfg['terrain_npz']) as old,np.load(final_cfg['terrain_npz']) as new:
                if not all(np.array_equal(old[k],new[k]) for k in ('vertices','faces','colors')):raise ValueError('ground replacement/clearance geometry mismatch')
            for k in ('scene_usd','gaussian_activity_exclusion','require_nurec'):final_cfg[k]=visual_cfg[k]
            config.write_text(json.dumps(final_cfg,indent=2))
        cfg=json.loads(config.read_text());coverage=config.parent/'coverage_report.json';report=json.loads(coverage.read_text())
        if len(cfg['starts'])!=a.robots or report['fleet_count']!=a.robots:raise ValueError('physical fleet count mismatch')
        if report['expected_tiles']!=len(meta['tiles']) or report.get('attempted_tiles')!=len(meta['tiles']):raise ValueError('full tile coverage mismatch')
        if report['processed_tiles']+report['rejected_tiles']!=len(meta['tiles']):raise ValueError('tile outcomes are incomplete')
        if not cfg.get('require_gaussian_body_guard') or not report.get('gaussian_body_clearance'):raise ValueError('prepared full fleet requires Gaussian body clearance evidence')
        if min(report['route_lengths_m'].values())<.5:raise ValueError('fleet contains a stationary planned route')
        validate_mission_assets(cfg)
        if a.adopt_config:
            config=work/'adopted_scene_config.json'
        cfg.update(source_ply_sha256=source_hash,scene_cache_key=key);config.write_text(json.dumps(cfg,indent=2))
        artifacts=[str(config),str(coverage),str(root/'full_scene_index.json'),str(root/'capture'/'full_analysis.json'),
                   cfg['scene_usd'],cfg['terrain_npz'],cfg['navigation_map'],cfg['obstacle_mesh_npz']]
        result={'scene_id':a.scene_id,'cache_key':key,'source_ply_sha256':source_hash,'scene_config':str(config),
                'full_scene_index':str(root/'full_scene_index.json'),'capture':str(root/'capture'),'coverage_report':str(coverage),
                'expected_tiles':len(meta['tiles']),'analyzed_tiles':len(analysis['records']),'physical_robot_count':a.robots,
                'scale_evidence':cfg['scale_evidence'],'parameters':params,'artifact_sha256':{p:sha(p) for p in artifacts},
                'note':'Complete indexed area processed; unknown regions remain forbidden; scale is estimated, not measured'}
        seal(result,config,work,getattr(a,'physics_gpu',0))
        if sha(a.source_ply)!=source_hash:
            raise ValueError('source PLY changed during preparation')
        temporary=index.with_suffix('.tmp.json');temporary.write_text(json.dumps(result,indent=2));temporary.replace(index)
        (work/'preparation.json').write_text(json.dumps(result,indent=2));print('FULL_SCENE_READY',str(index),flush=True);return result
    except BaseException as exc:
        (work/'failure.json').write_text(json.dumps({'type':type(exc).__name__,'error':str(exc)}));raise


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--source-ply',required=True);p.add_argument('--visual');p.add_argument('--scene-id',required=True)
    p.add_argument('--output',required=True);p.add_argument('--metric-model');p.add_argument('--reference-index');p.add_argument('--robots',type=int,default=10);p.add_argument('--step',type=float,default=.2)
    p.add_argument('--reuse-root');p.add_argument('--adopt-config');p.add_argument('--scale-evidence')
    p.add_argument('--physics-gpu',type=int,default=0);run(p.parse_args())
