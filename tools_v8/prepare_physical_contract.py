"""Create a new scene config with explicit frames and honest metric status."""
import argparse,hashlib,json
from pathlib import Path
from closed_loop_v8.physical_contract import environment_alignment,validate_contract


def prepare(config,output):
    path=Path(config);cfg=json.loads(path.read_text());out=Path(output).resolve();out.mkdir(parents=True,exist_ok=False)
    validate_contract(cfg)
    # Preserve the already aligned paired assets. No guessed metric factor,
    # rebuilt mesh, robot rescale, changed starts, paths or texture sampling.
    cfg['coordinate_frames']=dict({'visual':'source','terrain':'world','obstacles':'world','navigation':'world'},**cfg.get('coordinate_frames',{}))
    cfg['scale_evidence']=dict(cfg.get('scale_evidence',{}),status='UNVERIFIED_METRIC_SCALE',metric_calibrated=False,
        source_ply_sha256=cfg.get('source_ply_sha256'),reason='no measured lengths, calibrated trajectories or metric control points supplied')
    cfg['scene_scale_note']='尺度未实测验证；机器人保持原始米制尺寸。'
    cfg['physics_material_provenance']='simulation assumptions, not material properties recovered from Gaussian PLY'
    cfg['require_import_audit']=True
    alignment=environment_alignment(cfg).to_dict();alignment.update(status='UNVERIFIED_METRIC_SCALE',
        source_ply_sha256=cfg.get('source_ply_sha256'),source_config=str(path.resolve()),
        stage_meters_per_unit=1.,independent_validation_error_m=None,independent_checks=[],robot_asset_scale=1.,
        collision_vertices='already in world coordinates; do not apply the Gaussian root transform twice')
    (out/'alignment.json').write_text(json.dumps(alignment,indent=2))
    target=out/'scene_config.json';target.write_text(json.dumps(cfg,indent=2))
    sha=hashlib.sha256(target.read_bytes()).hexdigest()
    old_index=path.parent/'scene_index.json'
    assets=json.loads(old_index.read_text()).get('artifact_sha256',{}) if old_index.exists() else {}
    assets={p:v for p,v in assets.items() if Path(p)!=path}
    assets[str(target)]=sha
    index={'scene_id':cfg['scene_id'],'scene_config':str(target),'physical_robot_count':len(cfg['starts']),
        'source_ply_sha256':cfg.get('source_ply_sha256'),'scale_evidence':cfg['scale_evidence'],'artifact_sha256':assets}
    (out/'scene_index.json').write_text(json.dumps(index,indent=2))
    print(str(out/'scene_index.json'))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();prepare(a.config,a.output)
