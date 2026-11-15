"""Independent coverage proof plus optional ten-robot physical launch acceptance."""
import argparse,json,time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from tools_v8.launch_demo import resolve_scene_index
from closed_loop_v8.patrol import PatrolProgress


def verify(index,output,physics=False):
    cfg=json.loads(Path(resolve_scene_index(index)).read_text());out=Path(output);out.mkdir(parents=True,exist_ok=False)
    with np.load(cfg['navigation_map']) as d:
        origin=d['origin'];step=float(d['step']);proof={};air_sectors=[]
        for actor,route in cfg['patrol_routes'].items():
            ground=actor.startswith('G');mask=d['patrol_mask_'+actor] if ground else d['coverage_sector_'+actor];cells=np.argwhere(mask)
            points=np.array([cfg['starts'][actor],*[(p+[0] if len(p)==2 else p) for p in route]])[:,:2]
            distances=cKDTree(points).query(origin+cells*step)[0]
            radii=np.full(len(cells),cfg['coverage_ground_radius']) if ground else d['coverage_aerial_radius'][tuple(cells.T)]
            fraction=float(np.mean(distances<=radii+1e-6))
            if fraction<1:raise AssertionError(actor+': nominal footprint gaps')
            if not ground:air_sectors.append(mask)
            proof[actor]={'coverage_cells':len(cells),'planned_fraction':fraction,'actual_waypoints':len(route)}
        if not np.array_equal(np.logical_or.reduce(air_sectors),d['coverage_aerial_mask']):raise AssertionError('global air sector gap')
        import matplotlib;matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,ax=plt.subplots(figsize=(10,10));air=d['coverage_aerial_mask'];aircells=np.argwhere(air)[::30]
        ax.scatter(*(origin+aircells*step).T,s=.3,c='#dce7e1',label='Cleared scan envelope / planned')
        colors=plt.get_cmap('tab10')
        for i in range(1,6):
            actor=f'U{i}';route=np.array(cfg['patrol_routes'][actor]);ax.plot(route[:,0],route[:,1],'.-',lw=.6,ms=2,color=colors(i-1),label=f'{actor} assigned sweep')
            p=cfg['starts'][f'G{i}'];ax.scatter(*p[:2],marker='s',s=45,color=colors(i-1));ax.annotate(f'G{i}/U{i}',p[:2],xytext=(5,4),textcoords='offset points',fontsize=8)
        ax.set(xlabel='World X / assumed m',ylabel='World Y / assumed m',title='scene_002: planned survey, not completed coverage');ax.set_aspect('equal');ax.legend(fontsize=8);fig.tight_layout();fig.savefig(out/'coverage_plan.png',dpi=160);plt.close(fig)
    report={'planned_coverage':proof,'global_air_sector_union_complete':True,'source':'independent nearest-target footprint check; not real visibility GT','physical_test':None,'model_requests':0}
    if physics:
        from closed_loop_v8.isaac_adapter import IsaacAdapter
        cfg.update(active_gpu=1,resolution=[960,540],interactive_view=False)
        adapter=IsaacAdapter(cfg,out);tracker=PatrolProgress(cfg)
        try:
            initial={a:adapter.state(a) for a in adapter.robots};reached=set();adapter.capture(out/'initial_overview.png')
            for actor in adapter.robots:adapter.move(actor,cfg['sectors'][actor])
            seconds=90;started=time.perf_counter()
            for frame in range(seconds*30):
                adapter.tick();states={a:adapter.state(a) for a in adapter.robots};tracker.update(states)
                for actor,s in states.items():
                    dim=2 if s['kind']=='ground' else 3
                    if np.linalg.norm(np.array(s['position'][:dim])-cfg['sectors'][actor][:dim])<.2:reached.add(actor)
                if frame%150==0:print('COVERAGE_PHYSICS',round(frame/30,1),'reached',sorted(reached),flush=True)
                if len(reached)==10 and frame>=600:break
            if len(reached)!=10:raise AssertionError('not all ten robots reached their first actual point: '+str(sorted(reached)))
            final={a:adapter.state(a) for a in adapter.robots};snapshots={}
            import base64
            for actor in adapter.robots:
                snap=adapter.sensor_snapshot(actor,frame/30);(out/(actor+'_camera.jpg')).write_bytes(base64.b64decode(snap['camera'].pop('image').split(',',1)[1]));snapshots[actor]=snap
            adapter.capture(out/'final_overview.png')
            report['physical_test']={'reached_first_point':sorted(reached),'sim_seconds':frame/30,'wall_seconds':time.perf_counter()-started,
                'initial':initial,'final':final,'surface_guard':adapter.surface_audit,'peer_guard':adapter.peer_audit,'footprint_progress':tracker.snapshot()['coverage'],
                'full_patrol_completed':False,'sensor_snapshots':snapshots,'pose_writes_during_motion':0}
            # SimulationApp.close may terminate the interpreter; persist first.
            (out/'acceptance.json').write_text(json.dumps(report,indent=2));print('COVERAGE_ACCEPTANCE_COMPLETE',flush=True)
        finally:adapter.close()
    else:
        (out/'acceptance.json').write_text(json.dumps(report,indent=2));print('COVERAGE_ACCEPTANCE_COMPLETE',flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--scene-index',required=True);p.add_argument('--output',required=True);p.add_argument('--physics',action='store_true')
    a=p.parse_args();verify(a.scene_index,a.output,a.physics)
