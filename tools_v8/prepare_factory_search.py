"""Opt-in whole-factory ground/air search from a separately audited road proxy."""
import argparse,copy,hashlib,json,math
from pathlib import Path
import numpy as np
from closed_loop_v8.factory_roads import distributed_layout
from closed_loop_v8.scene_automation import SurfaceMap
from closed_loop_v8.cooperation_adapter import nadir_visible
from closed_loop_v8.road_navigation import tracking_safe_mask


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def prepare(source_index,road_config,output):
 source=json.loads(Path(source_index).read_text());old=json.loads(Path(source['scene_config']).read_text());cfg=json.loads(Path(road_config).read_text());root=Path(road_config).parent;out=Path(output).resolve()
 if out.exists():raise ValueError('new output required')
 report=json.loads((root/'ground_clearance_report.json').read_text())
 if 'layout' not in report or report['excluded_ground_m2']!=0:raise ValueError('road clearance/layout audit did not pass')
 with np.load(root/'navigation_cleared.npz') as d:nav={k:d[k].copy() for k in d.files}
 nav['tracking_support_safe']=nav['safe'].copy()
 nav['safe']=tracking_safe_mask(nav['safe'],float(nav['step']),margin=1.2)
 surface=SurfaceMap(nav['height'],nav['safe'],nav['origin'],float(nav['step']));layout=distributed_layout(surface)
 bounds=cfg['cooperation']['exploration']['mission_bounds'];step=float(nav['step']);origin=nav['origin'];shape=nav['safe'].shape
 pad0=np.maximum(0,np.ceil((origin-np.array([bounds[0],bounds[2]]))/step).astype(int));last=origin+(np.array(shape)-1)*step;pad1=np.maximum(0,np.ceil((np.array([bounds[1],bounds[3]])-last)/step).astype(int));pads=[(int(a),int(b)) for a,b in zip(pad0,pad1)]
 for k in list(nav):
  if nav[k].shape!=shape:continue
  nav[k]=np.pad(nav[k],pads,mode='constant',constant_values=False) if nav[k].dtype==bool else np.pad(nav[k],pads,mode='edge')
 nav['origin']=origin-pad0*step;nav['smooth_routes']=True
 # Reuse the proven high-altitude support mask in world coordinates.
 with np.load(old['navigation_map']) as data:
  ii,jj=np.indices(nav['height'].shape);world=nav['origin']+np.stack([ii,jj],axis=-1)*step;cells=np.rint((world-data['origin'])/float(data['step'])).astype(int)
  valid=np.all((cells>=0)&(cells<data['height'].shape),axis=-1);air=np.zeros(valid.shape,bool);top=np.full(valid.shape,np.nan,np.float32)
  air[valid]=data['aerial_safe'][tuple(cells[valid].T)];top[valid]=data['surface_top'][tuple(cells[valid].T)];air &= (world[:,:,0]>=bounds[0])&(world[:,:,0]<=bounds[1])&(world[:,:,1]>=bounds[2])&(world[:,:,1]<=bounds[3]);nav.update(aerial_safe=air,surface_top=top)
 out.mkdir(parents=True);navigation=out/'navigation_map.npz';np.savez_compressed(navigation,**nav);surface=SurfaceMap.load(navigation)
 starts={};center=np.array(layout['target']);spawn=center+[.35,.15]
 for i,p in enumerate(layout['starts'],1):
  starts['G'+str(i)]=[*p,surface.z(p)+.250943615];starts['U'+str(i)]=[*p,old['starts']['U'+str(i)][2]]
  if nadir_visible(starts['U'+str(i)],np.r_[spawn,surface.z(spawn)+.22],35.):raise ValueError('initial aerial target visibility')
  if not surface.aerial_is_safe(p):raise ValueError('paired aerial start lacks support')
 air_sectors=[s for s in old['cooperation']['exploration']['sectors'] if s['kind']=='aerial']
 cells=np.argwhere(nav['safe']);xy=nav['origin']+cells[::max(1,len(cells)//40000)]*step;selected=[];dist=np.full(len(xy),np.inf)
 for _ in range(72):
  k=int(np.argmax(xy[:,0])) if not selected else int(np.argmax(dist))
  if selected and dist[k]<12:break
  selected.append(xy[k].tolist());dist=np.minimum(dist,np.linalg.norm(xy-xy[k],axis=1))
 ground_sectors=[{'id':'G-F'+str(i+1).zfill(3),'kind':'ground','position':p} for i,p in enumerate(selected)]
 cfg.update(starts=starts,robot_start_yaws={a:0. for a in starts if a.startswith('G')},navigation_map=str(navigation),object_position=[100,100,-1000],
   dynamic_boxes=[dict(cfg['dynamic_boxes'][0],center=[*spawn.tolist(),surface.z(spawn)+.22])],mission_seconds=1400.,wall_time_budget_seconds=7200.,record_stride=20,ground_cruise_speed=1.1,wheel_acceleration_limit_rad_s2=4.,ground_solver_position_iterations=32,ground_solver_velocity_iterations=8,ground_motor_torque_limit_nm=40.,long_road_navigation=True,
   display_road_corridors=json.loads(Path(cfg['road_proxy_report']).read_text())['corridor_source']['corridors'],scene_scale_note='道路为源图推断的仿真代理；绝对尺度尚未实测，机器人资产尺寸保留。',
   scene_label='scene_002 · 全厂区空地联合搜索与跨区围控',sector_routes={},sectors={a:(p if a.startswith('U') else p[:2]) for a,p in starts.items()},patrol_routes={a:[p if a.startswith('U') else p[:2]] for a,p in starts.items()},
   mission='五组空地机器人分散在厂区道路，私有Agent自主选择未知分区搜索。实际发现后上报，无人机复核并持续锁定，至少三辆车分别接单沿道路跨区集合围控；其余机器人继续搜索。跟踪中断暂停并换机重新确认。道路为源图推断的仿真代理，尺度未实测。')
 cfg['cooperation']['arena'].update(center=center.tolist(),clearance=layout['arena_clearance'],radius=4.8,component_area=layout['connected_cells']*step**2,selection='distributed far-target selection on modeled road mesh')
 settings=cfg['cooperation'];settings.update(activate_at=0.,max_model_decisions=600)
 settings['director'].update(scout_actors=list(starts),ground_scout_eye_offset=[7.,-9.,9.])
 settings['exploration'].update(sectors=ground_sectors+air_sectors,lease_seconds=120.,ground_bounds=[(nav['origin']+cells.min(axis=0)*step).tolist(),(nav['origin']+cells.max(axis=0)*step).tolist()],supported_ground_area=float(nav['safe'].sum()*step**2),continue_unselected_ground_search=True,
   factory_ground=dict(layout,proxy_report=cfg['road_proxy_report'],scope='modeled visual road corridors, not measured reconstruction',ground_sector_count=len(ground_sectors),lateral_tracking_reserve_m=1.2,maximum_tracking_segment_m=8.))
 settings['exploration']['clear_core'].update(ground_bounds=settings['exploration']['ground_bounds'],supported_ground_area=settings['exploration']['supported_ground_area'])
 config=out/'scene_config.json';config.write_text(json.dumps(cfg,indent=2))
 artifacts={p:h for p,h in source['artifact_sha256'].items() if p not in {source['scene_config'],*(old.get(k) for k in ('scene_usd','terrain_npz','obstacle_mesh_npz','navigation_map','terrain_texture'))}}
 for p in [config,navigation,Path(cfg['terrain_npz']),Path(cfg['terrain_texture']),Path(cfg['scene_usd']),Path(cfg['road_proxy_report']),root/'ground_clearance_report.json',Path('config/scene002_visual_road_corridors.json').resolve()]:artifacts[str(p)]=digest(p)
 index=copy.deepcopy(source);index.update(scene_config=str(config),artifact_sha256=artifacts,note='Whole-factory modeled-road search; not default until same-source native and real-model acceptance')
 (out/'scene_index.json').write_text(json.dumps(index,indent=2));(out/'preparation.json').write_text(json.dumps(dict(layout,robots=starts,sectors=len(ground_sectors)+len(air_sectors),scale_status='UNVERIFIED_METRIC_SCALE'),indent=2));print(json.dumps(layout),flush=True)

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--source-index',required=True);p.add_argument('--road-config',required=True);p.add_argument('--output',required=True);a=p.parse_args();prepare(a.source_index,a.road_config,a.output)
