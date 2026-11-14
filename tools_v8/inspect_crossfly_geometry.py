"""Inspect supplied mesh ground support, independently of Gaussian radiance."""
import argparse,json
from pathlib import Path
import numpy as np
import trimesh


def inspect(scene, output):
    out=Path(output);out.mkdir(parents=True,exist_ok=True)
    mesh=trimesh.load(Path('/home/dataset-assist-0/datasets/CrossFly')/scene/'mesh.ply',process=False)
    centers=mesh.triangles_center;area=mesh.area_faces
    horizontal=np.abs(mesh.face_normals[:,2])>.97
    bins=np.arange(mesh.bounds[0,2]-.1,mesh.bounds[1,2]+.2,.1)
    hist,edges=np.histogram(centers[horizontal,2],bins=bins,weights=area[horizontal])
    peaks=np.argsort(hist)[-12:][::-1]
    report={'scene':scene,'bounds':mesh.bounds.tolist(),'horizontal_area':float(area[horizontal].sum()),
            'horizontal_height_peaks':[{'z':float((edges[i]+edges[i+1])/2),'area':float(hist[i])} for i in peaks]}
    (out/'mesh_analysis.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(12,10))
    sample=np.arange(len(centers))[::2]
    sc=ax.scatter(centers[sample,0],centers[sample,1],c=centers[sample,2],s=.5,cmap='terrain',vmin=mesh.bounds[0,2],vmax=mesh.bounds[1,2])
    ax.set_aspect('equal');ax.set_xlabel('source X');ax.set_ylabel('source Y');ax.grid(alpha=.2)
    fig.colorbar(sc,ax=ax,label='source Z');fig.savefig(out/'mesh_top.png',dpi=150);plt.close(fig)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--scene',default='yingzhouyuan');p.add_argument('--output',required=True)
    a=p.parse_args();inspect(a.scene,a.output)
