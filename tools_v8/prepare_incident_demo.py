"""Build an opt-in full-scene survey and one physical injected anomaly; no deployment."""
import argparse,json,math
from pathlib import Path
import numpy as np
from scipy import ndimage
from closed_loop_v8.scene_automation import SurfaceMap
from tools_v8.prepare_coverage_patrol import prepare
from tools_v8.prepare_paired_patrol import digest


def choose_incident(cfg,data):
    h=data['height'];origin=data['origin'];step=float(data['step']);safe=data['safe']&data['body_clear_safe'];patrol=data['coverage_ground_mask']
    labels,_=ndimage.label(safe);starts={a:p for a,p in cfg['starts'].items() if a.startswith('G')}
    start_labels={a:int(labels[tuple(np.rint((np.array(p[:2])-origin)/step).astype(int))]) for a,p in starts.items()}
    distance=ndimage.distance_transform_edt(~patrol)*step;slope=np.hypot(*np.gradient(h,step))
    candidate_mask=data['ground_mask'].astype(bool)&data['body_clear_safe']&(distance>=1.3)&(distance<=2.5)&(slope<.15)
    cells=np.argwhere(candidate_mask);xy=origin+cells*step;separation=np.linalg.norm(xy[:,None]-np.array([p[:2] for p in starts.values()])[None],axis=2)
    keep=(separation.min(axis=1)>=6.)&(separation.min(axis=1)<=25.)
    cells=cells[keep];xy=xy[keep]
    if not len(cells):raise ValueError('no supported off-route incident site')
    order=np.argsort(np.linalg.norm(xy-np.array(starts['G1'][:2]),axis=1));fallback=None
    for i in order[:250]:
        c=cells[i];position=xy[i];floor=float(h[tuple(c)]);mask=safe.copy();lo=np.maximum(0,c-3);hi=np.minimum(mask.shape,c+4)
        x,y=np.ogrid[lo[0]:hi[0],lo[1]:hi[1]];blocked=np.hypot(origin[0]+x*step-position[0],origin[1]+y*step-position[1])<=1.1
        mask[lo[0]:hi[0],lo[1]:hi[1]] &= ~blocked
        nav=SurfaceMap(h,mask,origin,step);responders=set()
        for dx in range(-3,4):
            for dy in range(-3,4):
                q=c+[dx,dy]
                if np.any(q<0) or np.any(q>=mask.shape) or not mask[tuple(q)] or abs(float(h[tuple(q)])-floor)>.15:continue
                target=origin+q*step;distance=float(np.linalg.norm(target-position))
                if not 1.2<=distance<=1.7:continue
                for actor,start in starts.items():
                    if actor in responders or labels[tuple(q)]!=start_labels[actor]:continue
                    try:nav.plan(start[:2],target,'ground');responders.add(actor)
                    except ValueError:pass
        if not responders:continue
        proposal={'id':'A1','position':[float(position[0]),float(position[1]),floor+.4],'size':[.6,.6,.8],
                  'activate_at':20.,'classification':'疑似违规堆放设备箱','keepout_radius':1.1,
                  'site_selection':'supported off-route patch with runtime-checked ground approaches','preflight_reachable_ground':sorted(responders),
                  'source':'explicit simulation event; not hidden real-world ground truth or an image-model detection'}
        if len(responders)>=2:return proposal
        fallback=proposal
    if fallback:return fallback
    raise ValueError('no incident site has a valid collision-aware response approach')


def build(index,quality,clearance_ply,output):
    out=Path(output).resolve();prepare(index,quality,clearance_ply,out,aerial_focal_mm=6.,aerial_speed=3.,coverage_margin=.85)
    cfg_path=out/'scene_config.json';cfg=json.loads(cfg_path.read_text())
    with np.load(cfg['navigation_map']) as raw:data={k:raw[k] for k in raw.files}
    incident=choose_incident(cfg,data);cfg.pop('verification_owner',None)
    cfg.update(incident=incident,inspection_range=1.8,communication_channel='mission_bus',
        communication_range_m=float(math.hypot(cfg['bounds'][1]-cfg['bounds'][0],cfg['bounds'][3]-cfg['bounds'][2])+1),
        record_stride=6,completion_coverage_fraction=.999,incident_director=True,preserve_configured_camera=True,
        camera_eye=[200.,-130.,20.],camera_target=[205.,-70.,1.],ground_camera_mount=[.65,0.,.6],
        scene_label='scene_002 · 全场巡检与异常协作处置',
        mission='十台机器人协同巡检整个可校验场景。遇到异常先上报，由发现者根据可达性选择地面响应者；现场复核取得证据并标记隔离，随后恢复巡检。完成所有巡检分区和异常闭环后才结束。')
    cfg_path.write_text(json.dumps(cfg,indent=2));manifest=json.loads((out/'scene_index.json').read_text());manifest['artifact_sha256'][str(cfg_path)]=digest(cfg_path)
    manifest['note']='opt-in incident demo; requires native physical and actual-model acceptance before promotion'
    (out/'scene_index.json').write_text(json.dumps(manifest,indent=2));(out/'incident_plan.json').write_text(json.dumps(incident,indent=2))
    print('INCIDENT_DEMO_BUILT',str(out/'scene_index.json'),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('scene-index','quality','clearance-ply','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();build(a.scene_index,a.quality,a.clearance_ply,a.output)
