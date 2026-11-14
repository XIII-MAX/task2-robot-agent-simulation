"""Select activity framing by ray visibility against the supplied static mesh."""
import argparse,copy,json
from pathlib import Path
import numpy as np
import trimesh
from closed_loop_v8.presentation import activity_camera


def choose(config,dataset):
    path=Path(config);cfg=json.loads(path.read_text());scene=cfg['scene_id'].removeprefix('crossfly_')
    mesh=trimesh.load(Path(dataset)/scene/'mesh.ply',process=False)
    points=[]
    for actor,p in cfg['starts'].items():
        p=np.array(p);p[2]+=.25 if actor.startswith('G') else 0.;points.append(p)
    points=np.array(points);records=[]
    for elevation in (55,70,82):
        for azimuth in np.arange(0,360,30):
            angle=np.deg2rad([azimuth,elevation]);direction=[np.cos(angle[0])*np.cos(angle[1]),np.sin(angle[0])*np.cos(angle[1]),np.sin(angle[1])]
            candidate=copy.deepcopy(cfg);candidate['activity_camera_direction']=direction
            eye,target=activity_camera(candidate);rays=points-eye;length=np.linalg.norm(rays,axis=1)
            locations,index,_=mesh.ray.intersects_location(np.repeat([eye],len(points),axis=0),rays/length[:,None],multiple_hits=False)
            blocked=np.zeros(len(points),bool)
            if len(locations):blocked[index]=np.linalg.norm(locations-eye,axis=1)<length[index]-.4
            records.append({'direction':direction,'eye':eye,'target':target,'visible':int((~blocked).sum()),
                            'blocked_actors':[a for a,b in zip(cfg['starts'],blocked) if b]})
    best=max(records,key=lambda r:(r['visible'],-r['eye'][2]))
    cfg['activity_camera_direction']=best['direction'];cfg['camera_eye']=best['eye'];cfg['camera_target']=best['target']
    path.write_text(json.dumps(cfg,indent=2));report={'method':'static mesh ray visibility, then lowest complete framing','selected':best,'candidates':records,
                                                 'note':'Gaussian radiance may still occlude differently from the mesh'}
    (path.parent/'camera_visibility.json').write_text(json.dumps(report,indent=2));print(json.dumps(best),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--dataset',default='/home/dataset-assist-0/datasets/CrossFly')
    a=p.parse_args();choose(a.config,a.dataset)
