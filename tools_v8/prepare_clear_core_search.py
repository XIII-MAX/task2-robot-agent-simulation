"""Make the complete estimated clear core searchable without inventing ground."""
import argparse,copy,hashlib,json
from pathlib import Path
import numpy as np
from closed_loop_v8.clear_core import quality_tiles,core_bounds,core_sectors,core_spawns
from closed_loop_v8.scene_automation import SurfaceMap
from closed_loop_v8.cooperation_adapter import nadir_visible

def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def prepare(source_index,full_scene_index,full_navigation_index,output):
    original=json.loads(Path(source_index).read_text());old_config=Path(original['scene_config']);cfg=json.loads(old_config.read_text())
    full=json.loads(Path(full_navigation_index).read_text());full_cfg=json.loads(Path(full['scene_config']).read_text());raw=json.loads(Path(full_scene_index).read_text())
    out=Path(output).resolve()
    if out.exists():raise ValueError('new output directory required')
    with np.load(cfg['navigation_map']) as data:nav={k:data[k].copy() for k in data.files if not k.startswith(('coverage_','patrol_mask_'))}
    with np.load(full_cfg['navigation_map']) as data:
        if not np.allclose(data['origin'],nav['origin']) or float(data['step'])!=float(nav['step']):raise ValueError('incompatible map coordinates')
        nav['aerial_safe']=data['aerial_safe'].copy();nav['surface_top']=data['surface_top'].copy()
    tiles,threshold=quality_tiles(raw,cfg['scene_scale']);bounds=core_bounds(tiles);margin=15.
    mission_bounds=[bounds[0]-margin,bounds[1]+margin,bounds[2]-margin,bounds[3]+margin]
    ii,jj=np.ogrid[:nav['height'].shape[0],:nav['height'].shape[1]];xx=nav['origin'][0]+ii*nav['step'];yy=nav['origin'][1]+jj*nav['step']
    nav['aerial_safe'] &= (xx>=mission_bounds[0])&(xx<=mission_bounds[1])&(yy>=mission_bounds[2])&(yy<=mission_bounds[3])
    surface=SurfaceMap(nav['height'],nav['safe'],nav['origin'],float(nav['step']),aerial_safe=nav['aerial_safe'],surface_top=nav['surface_top'])
    air_ids=[a for a in cfg['starts'] if a.startswith('U')];altitudes=[cfg['starts'][a][2] for a in air_ids]
    ceiling=cfg['gaussian_activity_exclusion']['height_envelope_m'][1]+3*cfg['gaussian_activity_exclusion']['maximum_sigma_m']
    if min(altitudes)<=ceiling+.5:raise ValueError('flight plane not above retained Gaussian support')
    sectors=core_sectors(tiles,surface,45.,min(altitudes));spawns=core_spawns(sectors,len(air_ids),cfg['cooperation']['arena']['center'],130.)
    for a,p,z in zip(air_ids,spawns,altitudes):cfg['starts'][a]=[float(p[0]),float(p[1]),z]
    if any(nadir_visible(cfg['starts'][a],cfg['dynamic_boxes'][0]['center'],35.) for a in air_ids):raise ValueError('air start already sees target')
    out.mkdir(parents=True);navpath=out/'navigation_map.npz';np.savez_compressed(navpath,**nav)
    width=bounds[1]-bounds[0];height=bounds[3]-bounds[2];middle=[(bounds[0]+bounds[1])/2,(bounds[2]+bounds[3])/2]
    report={'method':'upper 30 percent qualified Gaussian source-sample tile density; estimated visual core, not pixel visibility ground truth',
        'source_index':str(full_scene_index),'source_index_sha256':digest(full_scene_index),'quality_minimum_sample_count':threshold,'tiles':tiles,
        'clear_core_bounds':bounds,'clear_core_area':sum((t['bounds'][1]-t['bounds'][0])*(t['bounds'][3]-t['bounds'][2]) for t in tiles),
        'mission_bounds':mission_bounds,'air_search_sectors':len(sectors),'ground_bounds':cfg['cooperation']['exploration']['ground_bounds'],
        'supported_ground_area':cfg['cooperation']['exploration']['supported_ground_area'],'minimum_flight_clearance_above_retained_gaussians':min(altitudes)-ceiling,
        'air_initial_span':np.ptp(np.array([cfg['starts'][a][:2] for a in air_ids]),axis=0).tolist(),
        'limits':['ground remains restricted to existing reachable supported mesh','absolute metric scale unverified','native semantic simulation, not VLM']}
    reportpath=out/'clear_core_report.json';reportpath.write_text(json.dumps(report,indent=2))
    ground=[s for s in cfg['cooperation']['exploration']['sectors'] if s['kind']=='ground']
    cfg['cooperation']['exploration'].update(sectors=ground+sectors,lease_seconds=90.,mission_bounds=mission_bounds,search_focal_mm=35.,clear_core=report,
        continue_unselected_aerial_search=True,response_candidate_count=2,response_bid_grace_seconds=2.)
    eye=[middle[0],middle[1]-height*.65,max(width*.85,height*1.5)];target=[*middle,0.]
    cfg['cooperation'].update(neighbor_radius=float(np.ceil(max(width,height)*.65)),max_model_decisions=300,
        director={'search_eye':eye,'search_target':target,'scout_cycle_seconds':16.,'overview_seconds':8.,'scout_eye_offset':[65.,-85.,95.]})
    cfg.update(navigation_map=str(navpath),scene_label='scene_002 · 全清晰核心区联合搜索与围控',mission_seconds=720.,wall_time_budget_seconds=3600.,
        camera_eye=eye,camera_target=target,sector_routes={},sectors={a:(p if a.startswith('U') else p[:2]) for a,p in cfg['starts'].items()},
        patrol_routes={a:[p if a.startswith('U') else p[:2]] for a,p in cfg['starts'].items()},
        mission='在整个清晰核心区自主分区搜索；地面发现后报告，邻近无人机经模型决策前往复核并连续锁定，其余无人机继续探索；地面按可达路径报价、分别接单和就位，联合围控，断链后暂停并换机重新确认。')
    config=out/'scene_config.json';config.write_text(json.dumps(cfg,indent=2))
    artifacts={p:h for p,h in original['artifact_sha256'].items() if p not in (str(old_config),json.loads(old_config.read_text())['navigation_map'])}
    artifacts.update({str(p):digest(p) for p in (config,navpath,reportpath,Path(full_scene_index))})
    index=copy.deepcopy(original);index.update(scene_config=str(config),artifact_sha256=artifacts,note='Estimated full clear-core air search; supported ground only; requires same-source native and live acceptance')
    (out/'scene_index.json').write_text(json.dumps(index,indent=2));print(json.dumps(report),flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('source-index','full-scene-index','full-navigation-index','output'):p.add_argument('--'+name,required=True)
    a=p.parse_args();prepare(a.source_index,a.full_scene_index,a.full_navigation_index,a.output)
