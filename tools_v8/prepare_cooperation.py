"""Prepare a supported joint-task arena without changing scene scale/assets."""
import argparse,copy,hashlib,json,math
from pathlib import Path
import numpy as np
from scipy import ndimage
from closed_loop_v8.scene_automation import SurfaceMap

def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def select_arena(data,preferred,minimum_clearance=4.8):
    safe=data['safe'].astype(bool)&data['body_clear_safe'].astype(bool)&np.isfinite(data['height'])
    step=float(data['step']);clear=ndimage.distance_transform_edt(np.pad(safe,1))[1:-1,1:-1]*step
    candidates=np.argwhere(clear>=minimum_clearance)
    if not len(candidates):raise ValueError('insufficient supported arena clearance')
    xy=data['origin']+candidates*step;cell=candidates[np.argmin(np.linalg.norm(xy-np.asarray(preferred),axis=1))]
    labels,_=ndimage.label(safe);label=labels[tuple(cell)];center=data['origin']+cell*step
    return {'center':center.tolist(),'clearance':float(clear[tuple(cell)]),'component':int(label),'component_area':float(np.count_nonzero(labels==label)*step**2),'radius':4.5,'target_motion_radius':1.0,'selection':'distance transform of shared supported/body-clear navigation mask'}

def build_starts(data,arena,heights):
    nav=SurfaceMap(data['height'],data['safe'],data['origin'],float(data['step']),data.get('reference'))
    nav.interpolate_ground=True;starts={};yaws={};center=np.array(arena['center'])
    for i in range(5):
        angle=i*2*math.pi/5;xy=center+3.6*np.array([math.cos(angle),math.sin(angle)])
        if not nav.is_safe(xy):raise ValueError('distributed spawn outside supported arena')
        # Import in the asset's audited rest frame; native wheel control turns
        # the complete articulation during execution, without authored scaling.
        starts['G'+str(i+1)]=[*map(float,xy),nav.z(xy)+.250943615];yaws['G'+str(i+1)]=0.
        starts['U'+str(i+1)]=[*map(float,xy),float(heights['U'+str(i+1)])]
    return starts,yaws

def prepare(index,output):
    index=Path(index).resolve();original=json.loads(index.read_text());cfg=json.loads(Path(original['scene_config']).read_text());out=Path(output).resolve()
    if out.exists():raise ValueError('refusing to overwrite prepared scenario')
    with np.load(cfg['navigation_map']) as raw:data={k:raw[k].copy() for k in raw.files}
    arena=select_arena(data,cfg['starts']['G1'][:2]);heights={a:p[2] for a,p in cfg['starts'].items() if a.startswith('U')}
    starts,yaws=build_starts(data,arena,heights);center=np.array(arena['center']);step=float(data['step'])
    ii,jj=np.ogrid[:data['safe'].shape[0],:data['safe'].shape[1]]
    distance=np.hypot(data['origin'][0]+ii*step-center[0],data['origin'][1]+jj*step-center[1])
    nav={k:data[k] for k in ('height','reference','origin','step','surface_top','body_clear_safe','interpolate_ground') if k in data}
    nav['safe']=data['safe']&data['body_clear_safe']&(distance<=arena['radius']);nav['aerial_safe']=data['aerial_safe']&(distance<=7.)
    out.mkdir(parents=True);navigation=out/'navigation_map.npz';np.savez_compressed(navigation,**nav)
    surface=SurfaceMap.load(navigation);spawn=center+np.array([.35,.15]);floor=surface.z(spawn)
    for key in ('incident','incident_director','verification_owner','patrol_plan','global_aerial_survey','coverage_grid','sector_routes','object_position'):
        cfg.pop(key,None)
    cfg.update(starts=starts,robot_start_yaws=yaws,navigation_map=str(navigation),sectors={a:p if a.startswith('U') else p[:2] for a,p in starts.items()},
               patrol_routes={a:[p if a.startswith('U') else p[:2]] for a,p in starts.items()},
               dynamic_boxes=[{'id':'T1','center':[float(spawn[0]),float(spawn[1]),floor+.22],'size':[.5,.5,.4],'mass':2.}],
               mission_seconds=360.,wall_time_budget_seconds=2400.,record_stride=6,aerial_max_speed=1.2,
               aerial_camera_focal_mm=600.,aerial_camera_nadir=True,sensor_far_clip=5000.,preserve_configured_camera=True,
               camera_eye=[float(center[0]+8),float(center[1]-11),15.],camera_target=[*map(float,center),floor],
               scene_label='scene_002 · 空地紧耦合动态围控',communication_channel='bounded_neighbor',
               mission='搜索仿真移动载荷，机器人通过邻域消息和真实模型协商角色。无人机持续跟踪，三台地面保持动态围控；观测链中断时暂停，换跟踪者并重新确认后继续。')
    goals={}
    for a,p in starts.items():
        if a.startswith('U'):
            angle=int(a[1:])*2*math.pi/5;goals[a]=[p,[float(center[0]+1.8*math.cos(angle)),float(center[1]+1.8*math.sin(angle)),p[2]]]
        else:goals[a]=[p[:2]]
    cfg['cooperation']={'arena':arena,'activate_at':4.,'target_id':'T1','radius':1.8,'ready_tolerance':.32,'position_tolerance':.35,
                        'hold_seconds':10.,'minimum_target_displacement':.25,'max_target_age':1.,'search_goals':goals,
                        'fault_after_joint_seconds':3.,'observation_fault_duration':15.,'max_model_decisions':80,
                        'description':'dynamic geometric containment with fresh tracking; no grasping, transport or sealed physical fence'}
    config=out/'scene_config.json';config.write_text(json.dumps(cfg,indent=2))
    artifacts={p:h for p,h in original.get('artifact_sha256',{}).items() if p not in (original['scene_config'],json.loads(Path(original['scene_config']).read_text())['navigation_map'])}
    artifacts.update({str(config):digest(config),str(navigation):digest(navigation)})
    result=copy.deepcopy(original);result.update(scene_config=str(config),artifact_sha256=artifacts,note='Opt-in coupled task; native preflight/live acceptance required before promotion')
    (out/'scene_index.json').write_text(json.dumps(result,indent=2));(out/'arena.json').write_text(json.dumps(arena,indent=2))
    print(json.dumps({'scene_index':str(out/'scene_index.json'),'arena':arena,'robots':len(starts)}));return out/'scene_index.json'

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--scene-index',required=True);p.add_argument('--output',required=True);a=p.parse_args();prepare(a.scene_index,a.output)
