"""Derive an explicitly approximate collision surface from the same visual frame."""
import argparse
import json
from pathlib import Path
import numpy as np
from closed_loop_v8.geometry import SOURCE_TO_WORLD,matrix_quaternion
from closed_loop_v8.alignment import SceneAlignment


def local_road_config(alignment_path=None):
    """Small authored physics patch, not a mesh reconstructed from Gaussian means."""
    path=Path(alignment_path) if alignment_path else Path(__file__).resolve().parents[1]/'config/scene_alignment.json'
    alignment=SceneAlignment.load(path)
    # Source-anchored approximate road centre; dimensions below stay in metres.
    center=alignment.transform([-.7890455414736167,1.0729462768517075,1.788629804497412])
    cx,cy,floor=map(float,center)
    xmin,xmax=cx-3.2,cx+3.3;ymin,ymax=cy-5.6,cy+5.9
    xs=np.arange(xmin,xmax+.001,.25);ys=np.arange(ymin,ymax+.001,.25)
    vertices=np.array([[x,y,floor] for x in xs for y in ys],dtype='float32');faces=[];ny=len(ys)
    for i in range(len(xs)-1):
        for j in range(ny-1):
            a=i*ny+j;b=(i+1)*ny+j;faces.extend([[a,b,a+1],[a+1,b,b+1]])
    def ground(x,y):return [cx+x,cy+y,floor+.29]
    def air(x,y,h):return [cx+x,cy+y,floor+h]
    # Authored barriers have a real 1.8m opening; they are visible test props.
    gap_center=cx-.3;wall_y=cy+.4;gap=1.8
    walls=[]
    for left,right in [(xmin,gap_center-gap/2),(gap_center+gap/2,xmax)]:
        walls.append({'center':[(left+right)/2,wall_y,floor+.5],'size':[right-left,.18,1.]})
    cfg={'scene_usd':'/home/dataset-assist-0/datasets/derived/scene001_nurec/scene001.usdz',
         'scene_scale':alignment.scale,'scene_translation':alignment.translation.tolist(),
         'scene_orientation':matrix_quaternion(alignment.rotation).tolist(),'alignment':alignment.to_dict(),
         'floor_z':floor-.2,'hide_ground':True,'ground_reference_z':floor,'altitude_range':[.4,6.],
         'starts':{'G1':ground(-.3,-3.1),'G2':ground(-1.7,1.9),'U1':air(-1.7,-3.1,2),'U2':air(1.8,-3.1,3)},
         'sectors':{'G1':[gap_center,cy+3.6],'G2':[cx-1.7,cy+3.8],
                    'U1':air(-1.7,3,2),'U2':air(1.8,3,3)},
         'object_position':[cx-1.7,cy+3.8,floor+.06],
         'bounds':[xmin+.4,xmax-.4,ymin+.4,ymax-.4],
         'collision_boxes':walls,'show_collision':True,
         'dynamic_boxes':[{'id':'PushBox','center':[cx+1.8,cy-1.4,floor+.225],
                           'size':[.45,.45,.45],'mass':.3}],
         'camera_eye':[cx-8,cy-11,floor+10],'camera_target':[cx,cy+.4,floor+.5],
         'resolution':[1280,720],'sensor_radius':{'ground':1.6,'aerial':5.},
         'collision_grid_step_m':.25,'physics_material':{'static_friction':.8,'dynamic_friction':.65,'restitution':0.},
         'scale_note':'User selected C: 30 metres/source unit; estimated, not measured calibration; robots retain source dimensions',
         'collision_note':'Authored local flat road proxy and test barriers, not reconstructed building geometry; surface alignment is approximate'}
    return cfg,vertices,np.array(faces,dtype='int32')


def prepare_local(output,alignment_path=None):
    out=Path(output);out.mkdir(parents=True,exist_ok=True)
    cfg,vertices,faces=local_road_config(alignment_path)
    np.savez_compressed(out/'collision_terrain.npz',vertices=vertices,faces=faces)
    cfg['terrain_npz']=str((out/'collision_terrain.npz').resolve())
    (out/'scene001_demo.json').write_text(json.dumps(cfg,indent=2),encoding='utf-8')
    (out/'scene_alignment.json').write_text(json.dumps(cfg['alignment'],indent=2),encoding='utf-8')
    print('LOCAL_SCENE_CONFIG',out/'scene001_demo.json',flush=True)


def prepare(output,scale=5.):
    source=Path('/home/dataset-assist-0/datasets/incoming/ply_scenes/scene_001/points_sample.npz')
    cloud=np.load(source);raw=cloud['xyz'].astype(float)
    # Dominant courtyard plane fitted from neutral-color samples (seed7, 700 RANSAC trials).
    normal=np.array([.01934655,-.44535854,.8951432]);normal/=np.linalg.norm(normal)
    cross=np.cross(normal,[0,0,1]);k=np.array([[0,-cross[2],cross[1]],[cross[2],0,-cross[0]],[-cross[1],cross[0],0]])
    alignment=np.eye(3)+k+k@k/(1+normal[2]);rotation=alignment@SOURCE_TO_WORLD
    offset=-.7535706+2.5*normal[2]
    xyz=(raw@rotation.T+[0,0,offset])*scale
    out=Path(output);out.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(out/'world_points.npz',xyz=xyz,rgb=cloud['rgb'])
    # Height cells are only used where a low visible surface exists. This is a
    # point-derived collision proxy, not a measured reconstruction mesh.
    factor=scale/3.
    step=.25*factor;xs=np.arange(-4*factor,4.001*factor,step);ys=np.arange(-3*factor,4.001*factor,step)
    heights=np.empty((len(xs),len(ys)))
    for i,x in enumerate(xs):
        for j,y in enumerate(ys):
            distance=(xyz[:,0]-x)**2+(xyz[:,1]-y)**2
            nearby=xyz[(distance<(.35*factor)**2)&(xyz[:,2]>-1.5*factor)&(xyz[:,2]<.7*factor),2]
            heights[i,j]=np.percentile(nearby,25) if len(nearby)>4 else np.nan
    # Interpolate missing cells only from the closest observed low surface.
    valid=np.argwhere(np.isfinite(heights))
    if len(valid)==0:raise ValueError('no collision ground samples')
    for i,j in np.argwhere(~np.isfinite(heights)):
        q=valid[np.argmin(np.sum((valid-[i,j])**2,axis=1))];heights[i,j]=heights[tuple(q)]
    vertices=[[float(x),float(y),float(heights[i,j])] for i,x in enumerate(xs) for j,y in enumerate(ys)]
    faces=[];ny=len(ys)
    for i in range(len(xs)-1):
        for j in range(len(ys)-1):
            a=i*ny+j;b=(i+1)*ny+j;faces.extend([[a,b,a+1],[a+1,b,b+1]])
    np.savez_compressed(out/'collision_terrain.npz',vertices=np.array(vertices,dtype='float32'),faces=np.array(faces,dtype='int32'))
    def ground(x,y):return float(heights[np.argmin(abs(xs-x)),np.argmin(abs(ys-y))])
    boxes=[]
    for x in np.arange(-10*factor,10*factor,.6*factor):
        for y in np.arange(-8*factor,10*factor,.6*factor):
            z=xyz[(abs(xyz[:,0]-x)<.3*factor)&(abs(xyz[:,1]-y)<.3*factor),2]
            if len(z)>35 and np.mean(z>1.3*factor)>.8:
                top=float(np.clip(np.percentile(z,90),1.3*factor,10*factor))
                boxes.append({'center':[float(x),float(y),top/2-.2*factor],'size':[.6*factor,.6*factor,top+.4*factor]})
    def xy(x,y):return [x*factor,y*factor]
    def pose(x,y):
        x,y=xy(x,y);return [x,y,ground(x,y)+.3]
    cfg={'scene_usd':str(out/'scene001.usdz'),'scene_translation':[0,0,float(offset*scale)],
         'scene_orientation':matrix_quaternion(rotation).tolist(),'scene_scale':scale,
         'scene_crop_min':[-5.5,-3.5,-4.5],'scene_crop_max':[5.5,3.5,4.5],
         'terrain_npz':str(out/'collision_terrain.npz'),'floor_z':-1.6*factor,'hide_ground':True,
         'starts':{'G1':pose(-1.5,-1.3),'G2':pose(-1.8,1.1),
                   'U1':xy(-3.,-2.)+[5.*factor],'U2':xy(2.,-1.)+[6.*factor]},
         'sectors':{'G1':xy(-1.7,-.4),'G2':xy(-1.7,3.),
                    'U1':xy(-.6,3.)+[5.*factor],'U2':xy(0.,2.)+[6.*factor]},
         'object_position':xy(-1.65,2.95)+[ground(*xy(-1.65,2.95))+.06],
         'camera_eye':[10*factor,-14*factor,12*factor],'camera_target':[.5*factor,0,1.5*factor],'resolution':[1280,720],
         'bounds':[-5*factor,5*factor,-4*factor,4*factor],'sensor_radius':{'ground':1.6,'aerial':5.},
         'collision_boxes':boxes,
         'scale_note':f'{scale} metres/source unit is an uncalibrated demonstration choice, adjusted after user visual feedback; robot dimensions remain unchanged',
         'collision_note':'Approximate lower-surface proxy from sampled points; no real collision mesh supplied'}
    (out/'scene001_demo.json').write_text(json.dumps(cfg,indent=2))
    (out/'transform_manifest.json').write_text(json.dumps({'rotation':rotation.tolist(),'translation':cfg['scene_translation'],
        'scale':scale,'source':str(source),'plane_normal_in_y_down_corrected_frame':normal.tolist(),
        'plane_fit':'neutral RGB subset; seed7; 700 trials; 3771/15000 inliers within0.06 source units',
        'metric_calibrated':False,'collision_accuracy':'approximate'},indent=2))
    print('SCENE_CONFIG',out/'scene001_demo.json',flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--scale',type=float,default=30.)
    p.add_argument('--local-road',action='store_true');p.add_argument('--alignment')
    a=p.parse_args()
    if a.local_road:prepare_local(a.output,a.alignment)
    else:prepare(a.output,a.scale)
