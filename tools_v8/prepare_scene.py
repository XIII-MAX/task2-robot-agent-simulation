"""Derive an explicitly approximate collision surface from the same visual frame."""
import argparse
import json
from pathlib import Path
import numpy as np
from closed_loop_v8.geometry import SOURCE_TO_WORLD,matrix_quaternion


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
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--scale',type=float,default=5.)
    a=p.parse_args();prepare(a.output,a.scale)
