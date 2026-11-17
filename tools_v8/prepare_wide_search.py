"""Expand mission support to the original connected scene geometry, never scale robots."""
import argparse,copy,hashlib,json,math
from pathlib import Path
import numpy as np
from scipy import ndimage
from closed_loop_v8.scene_automation import SurfaceMap
from closed_loop_v8.cooperation_adapter import nadir_visible

def spread_points(points,count,minimum=2.):
 points=np.asarray(points,float);chosen=[points[np.argmax(points[:,0])]]
 while len(chosen)<count:
  distances=np.min(np.linalg.norm(points[:,None,:]-np.array(chosen)[None,:,:],axis=2),axis=1);i=int(np.argmax(distances))
  if distances[i]<minimum:raise ValueError('insufficient separated supported positions')
  chosen.append(points[i])
 return np.array(chosen)

def search_sectors(points,cruise,spacing=8.,ground_count=12):
 points=np.asarray(points,float);ground=spread_points(points,ground_count,minimum=2.);result=[]
 for i,p in enumerate(ground):result.append({'id':'G-S'+str(i+1).zfill(2),'kind':'ground','position':p.tolist()})
 low=points.min(axis=0);high=points.max(axis=0)
 for x in np.arange(low[0],high[0]+spacing/2,spacing):
  for y in np.arange(low[1],high[1]+spacing/2,spacing):result.append({'id':'U-S'+str(len(result)-ground_count+1).zfill(2),'kind':'aerial','position':[float(x),float(y),float(cruise[2])]})
 return result

def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def prepare(coop_index,wide_index,output):
 original=json.loads(Path(coop_index).read_text());cfg=json.loads(Path(original['scene_config']).read_text());base_index=json.loads(Path(wide_index).read_text());base_cfg=json.loads(Path(base_index['scene_config']).read_text());out=Path(output).resolve()
 if out.exists():raise ValueError('refusing to overwrite a scenario')
 with np.load(base_cfg['navigation_map']) as raw:data={k:raw[k].copy() for k in raw.files}
 center=np.array(cfg['cooperation']['arena']['center']);safe=data['safe'].astype(bool)&data['body_clear_safe'].astype(bool);labels,n=ndimage.label(safe);cell=tuple(np.rint((center-data['origin'])/data['step']).astype(int));component=int(labels[cell]);safe=labels==component
 if not component:raise ValueError('target arena has no supported connected component')
 cells=np.argwhere(safe);points=data['origin']+cells*float(data['step']);far=points[np.linalg.norm(points-center,axis=1)>22.];spawns=spread_points(far,5,minimum=3.)
 nav={k:data[k] for k in ('height','reference','origin','step','surface_top','body_clear_safe','interpolate_ground') if k in data};nav['safe']=safe
 middle=(points.min(axis=0)+points.max(axis=0))/2;bounds=[float(middle[0]-50),float(middle[0]+50),float(middle[1]-40),float(middle[1]+40)]
 ii,jj=np.ogrid[:safe.shape[0],:safe.shape[1]];xx=data['origin'][0]+ii*data['step'];yy=data['origin'][1]+jj*data['step'];nav['aerial_safe']=data['aerial_safe'].astype(bool)&(xx>=bounds[0])&(xx<=bounds[1])&(yy>=bounds[2])&(yy<=bounds[3])
 out.mkdir(parents=True);navigation=out/'navigation_map.npz';np.savez_compressed(navigation,**nav);surface=SurfaceMap.load(navigation);starts={};old_starts=copy.deepcopy(cfg['starts'])
 for i,p in enumerate(spawns):
  ground='G'+str(i+1);air='U'+str(i+1);starts[ground]=[*p.tolist(),surface.z(p)+.250943615];starts[air]=[*p.tolist(),old_starts[air][2]]
  if nadir_visible(starts[air],cfg['dynamic_boxes'][0]['center'],300.):raise ValueError('spawn can already see the target')
 sectors=search_sectors(points,[0,0,float(min(p[2] for a,p in starts.items() if a.startswith('U')))],spacing=7.,ground_count=12)
 # The search grid is derived from terrain extent, not the hidden target.
 for s in sectors:
  if s['kind']=='aerial' and not surface.aerial_is_safe(s['position'][:2]):raise ValueError('aerial search endpoint unsupported')
 cfg.update(starts=starts,robot_start_yaws={a:0. for a in starts if a.startswith('G')},navigation_map=str(navigation),resolution=[1280,720],record_stride=10,
            sectors={a:p if a.startswith('U') else p[:2] for a,p in starts.items()},patrol_routes={a:[p if a.startswith('U') else p[:2]] for a,p in starts.items()},
            mission_seconds=600.,wall_time_budget_seconds=3600.,preserve_configured_camera=True,scene_label='scene_002 · 广域联合搜索与动态围控',
            camera_eye=[float(middle[0]+25),float(middle[1]-40),55.],camera_target=[*middle.tolist(),float(surface.z(center))],
            mission='十台机器人自主选择未知搜索区，交换搜索声明和发现报告；发现目标后无人机持续锁定，地面独立报价并组成围控团队，长程集合后联合动态围控。跟踪中断必须暂停、换机并重新确认。')
 cfg.pop('teams',None);settings=cfg['cooperation'];settings.pop('search_goals',None)
 settings.update(activate_at=0.,minimum_lock_seconds=1.,neighbor_radius=40.,max_model_decisions=180,
                 exploration={'sectors':sectors,'lease_seconds':30.,'arrival_tolerance':.8,'mission_bounds':bounds,'ground_bounds':[points.min(axis=0).tolist(),points.max(axis=0).tolist()],
                              'supported_ground_area':int(safe.sum())*float(data['step'])**2,'search_focal_mm':300.,'lock_focal_mm':600.,'ground_detection_range':18.},
                 director={'search_eye':cfg['camera_eye'],'search_target':cfg['camera_target']})
 config=out/'scene_config.json';config.write_text(json.dumps(cfg,indent=2));artifacts={p:h for p,h in original['artifact_sha256'].items() if p not in (original['scene_config'],json.loads(Path(original['scene_config']).read_text())['navigation_map'])};artifacts.update({str(config):digest(config),str(navigation):digest(navigation)})
 index=copy.deepcopy(original);index.update(scene_config=str(config),artifact_sha256=artifacts,note='Wide search opt-in; actual DeepSeek/native acceptance required before default promotion')
 (out/'scene_index.json').write_text(json.dumps(index,indent=2));report={'scene_index':str(out/'scene_index.json'),'ground_component':component,'ground_area':settings['exploration']['supported_ground_area'],'ground_bounds':settings['exploration']['ground_bounds'],'mission_bounds':bounds,'search_sectors':len(sectors),'initial_target_visible':False,'spawns':starts};(out/'preparation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
 return out/'scene_index.json'

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--cooperation-index',required=True);p.add_argument('--wide-index',required=True);p.add_argument('--output',required=True);a=p.parse_args();prepare(a.cooperation_index,a.wide_index,a.output)
