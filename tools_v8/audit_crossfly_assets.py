"""Inspect actual public Gaussian/mesh data without inferring metric accuracy."""
import argparse,hashlib,json
from pathlib import Path
from urllib.request import urlopen
import numpy as np


def header(path):
    fields=[];count=None
    with Path(path).open('rb') as f:
        for _ in range(200):
            line=f.readline().decode('ascii').strip();parts=line.split()
            if parts[:2]==['element','vertex']:count=int(parts[2])
            elif parts[:1]==['element'] and count is not None:break
            if parts[:2]==['property','float']:fields.append((parts[2],'<f4'))
            if line=='end_header':return count,np.dtype(fields),f.tell()
    raise ValueError('unsupported Gaussian header')


def audit(folder,out):
    base=Path(folder);dest=Path(out);dest.mkdir(parents=True,exist_ok=True);report={}
    for scene in ('yingzhouyuan','yinluyuan'):
        with urlopen('https://www.modelscope.cn/api/v1/datasets/bozhi233/CrossFly/repo/tree?Revision=master&Root='+scene,timeout=30) as f:remote=json.load(f)
        (dest/(scene+'_remote_tree.json')).write_text(json.dumps(remote,indent=2))
        files={r['Name']:r for r in remote['Data']['Files']};ply=base/scene/'3dgs.ply'
        count,dtype,offset=header(ply);data=np.memmap(ply,dtype=dtype,mode='r',offset=offset,shape=(count,))
        sample=data[::max(1,count//300000)];xyz=np.column_stack([sample[k] for k in ('x','y','z')])
        import trimesh
        mesh=trimesh.load(base/scene/'mesh.ply',process=False)
        hashes={}
        for name in ('3dgs.ply','mesh.ply'):
            p=base/scene/name;h=hashlib.sha256()
            with p.open('rb') as f:
                for chunk in iter(lambda:f.read(8*1024*1024),b''):h.update(chunk)
            hashes[name]=h.hexdigest()
            assert p.stat().st_size==files[name]['Size']
            assert h.hexdigest()==files[name]['Sha256'],'cached file differs from official dataset'
        n_rest=sum(k.startswith('f_rest_') for k in dtype.names)
        report[scene]={'count':count,'field_count':len(dtype.names),'sh_degree':int(np.sqrt(n_rest/3+1)-1),
                       'xyz_percentiles_1_50_99':np.percentile(xyz,[1,50,99],axis=0).tolist(),
                       'log_scale_percentiles':np.percentile(np.column_stack([sample[f'scale_{i}'] for i in range(3)]),[1,50,99],axis=0).tolist(),
                       'mesh_bounds':mesh.bounds.tolist(),'mesh_vertices':len(mesh.vertices),'mesh_faces':len(mesh.faces),
                       'official_sha256_matches':hashes,'official_revision':remote['Data'].get('LatestCommitter')}
        print(scene,json.dumps(report[scene]),flush=True)
    (dest/'asset_audit.json').write_text(json.dumps(report,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--dataset',required=True);p.add_argument('--output',required=True);a=p.parse_args();audit(a.dataset,a.output)
