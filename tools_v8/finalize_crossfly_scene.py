"""Adopt a complete native texture bake and verify unchanged paired geometry."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
import trimesh
from PIL import Image
from closed_loop_v8.presentation import activity_camera
from closed_loop_v8.acceptance import validate_mission_assets


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda:f.read(8*1024*1024),b''):h.update(block)
    return h.hexdigest()


def finalize(config,dataset):
    path=Path(config).resolve();cfg=json.loads(path.read_text());root=path.parent
    report=json.loads((root/'preparation.json').read_text());scene=report['scene'];source=Path(dataset)/scene
    bake_root=root/'native_ground_bake';meta=json.loads((bake_root/'bake.json').read_text());atlas=bake_root/'ground_native_atlas.png'
    if (bake_root/'failure.json').exists() or len(meta['rendered_tiles'])!=meta['tile_grid']**2:
        raise ValueError('native ground bake incomplete')
    if {tuple(t['tile']) for t in meta['rendered_tiles']}!={(i,j) for i in range(meta['tile_grid']) for j in range(meta['tile_grid'])}:
        raise ValueError('native texture tiles missing or duplicated')
    with Image.open(atlas) as im:
        if im.size!=(meta['size'],meta['size']):raise ValueError('atlas resolution mismatch')
    original=trimesh.load(source/'mesh.ply',process=False)
    with np.load(cfg['terrain_npz']) as g,np.load(cfg['obstacle_mesh_npz']) as o:
        if not np.array_equal(g['vertices'],np.asarray(original.vertices,dtype=np.float32)) or not np.array_equal(o['vertices'],g['vertices']):
            raise ValueError('paired mesh vertex coordinates changed')
        combined=np.r_[g['faces'],o['faces']];expected=np.asarray(original.faces,dtype=np.int32)
        def ordered(f):return f[np.lexsort((f[:,2],f[:,1],f[:,0]))]
        if not np.array_equal(ordered(combined),ordered(expected)):raise ValueError('original collision triangle set changed')
    cfg.update(terrain_texture=str(atlas),terrain_double_sided=True,activity_camera_padding=2.5,
        coordinate_frames={'visual':'source','terrain':'world','obstacles':'world','navigation':'world'},
        scene_label='CrossFly · '+scene,scene_scale_note='沿用配套扫描坐标，尚未实测标定。',
        source_ply_sha256=sha(source/'3dgs.ply'),source_mesh_sha256=sha(source/'mesh.ply'),
        ground_texture_provenance={'method':'native NuRec perspective RGB projected onto the original ground mesh',
                                  'bake':str(bake_root/'bake.json'),'sha256':sha(atlas),'resolution':[meta['size'],meta['size']]})
    cfg['camera_eye'],cfg['camera_target']=activity_camera(cfg)
    validate_mission_assets(cfg)
    path.write_text(json.dumps(cfg,indent=2))
    from tools_v8.choose_crossfly_camera import choose
    choose(path,dataset)
    cfg=json.loads(path.read_text())
    if 'texture_sample_distance_percentiles' in report:
        # This legacy field sampled unused rectangular atlas pixels as well.
        # It is not a correspondence or quality measure of displayed triangles.
        report['fallback_atlas_all_pixel_distance_percentiles_not_a_quality_metric']=report.pop('texture_sample_distance_percentiles')
    report.update(texture_method=cfg['ground_texture_provenance']['method'],native_texture_tiles=len(meta['rendered_tiles']),
                  native_texture_sha256=sha(atlas),complete_original_mesh_triangle_set_verified=True,
                  source_ply_sha256=cfg['source_ply_sha256'],source_mesh_sha256=cfg['source_mesh_sha256'])
    (root/'preparation.json').write_text(json.dumps(report,indent=2))
    assets=[path,Path(cfg['scene_usd']),Path(cfg['terrain_npz']),Path(cfg['obstacle_mesh_npz']),Path(cfg['navigation_map']),atlas]
    index={'scene_id':cfg['scene_id'],'scene_config':str(path),'physical_robot_count':len(cfg['starts']),
           'source_ply_sha256':cfg['source_ply_sha256'],'scale_evidence':cfg['scale_evidence'],
           'artifact_sha256':{str(p):sha(p) for p in assets},'note':'offline prepared; real Agent requests remain paused'}
    (root/'scene_index.json').write_text(json.dumps(index,indent=2));print('CROSSFLY_NATIVE_READY',str(root/'scene_index.json'),flush=True)
    return index


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--dataset',default='/home/dataset-assist-0/datasets/CrossFly')
    a=p.parse_args();finalize(a.config,a.dataset)
