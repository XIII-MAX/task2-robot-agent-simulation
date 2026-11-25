"""Audit saved candidate bytes and synthetic view consistency; never claims GT accuracy."""
import argparse, hashlib, json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from tools_v8.audit_crossfly_assets import header
from tools_v8.blur_lab_distill import geometry_hash


def read_ply(path):
    count, dtype, offset = header(path)
    return np.memmap(path, dtype=dtype, mode='r', offset=offset, shape=(count,))


def image(path):
    return np.asarray(Image.open(path).convert('RGB')).astype(np.float32)/255


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(8*1024*1024), b''): h.update(block)
    return h.hexdigest()


def projection_pairs(a, b, renders):
    """Nearest-pixel forward warp using synthetic expected depth; exclude occlusions."""
    depth = np.load(renders/(a['id']+'_expected_depth.npy'))
    depth_b = np.load(renders/(b['id']+'_expected_depth.npy'))
    alpha = np.load(renders/(a['id']+'_alpha.npy'))[..., 0]
    alpha_b = np.load(renders/(b['id']+'_alpha.npy'))[..., 0]
    height, width = depth.shape
    y, x = np.mgrid[:height, :width]
    k = np.array(a['intrinsics']); kb = np.array(b['intrinsics'])
    camera = np.stack([x, y, np.ones_like(x)], -1).reshape(-1, 3)@np.linalg.inv(k).T
    camera *= depth.reshape(-1, 1)
    w2a = np.array(a['source_world_to_camera_opencv']); w2b = np.array(b['source_world_to_camera_opencv'])
    ab = w2b@np.linalg.inv(w2a)
    transformed = camera@ab[:3, :3].T + ab[:3, 3]
    z = transformed[:, 2]; uv = transformed@kb.T
    uv = uv[:, :2]/np.maximum(z[:, None], 1e-8)
    xi, yi = np.rint(uv).astype(int).T
    valid = np.isfinite(depth.reshape(-1)) & (depth.reshape(-1)>0) & (z>0) & (alpha.reshape(-1)>.99)
    valid &= (xi>=0) & (xi<width) & (yi>=0) & (yi<height)
    src = np.flatnonzero(valid); dst = yi[src]*width+xi[src]
    visible = (alpha_b.reshape(-1)[dst]>.99) & (np.abs(depth_b.reshape(-1)[dst]-z[src])/np.maximum(z[src], 1e-8)<.02)
    return src[visible], dst[visible]


def contact_sheet(rows, columns, target):
    w, h, caption = 384, 256, 30
    canvas = Image.new('RGB', (w*len(columns), (h+caption)*len(rows)), 'white')
    draw = ImageDraw.Draw(canvas)
    for row, (view, paths) in enumerate(rows):
        for col, (label, _) in enumerate(columns):
            y = row*(h+caption)
            draw.text((col*w+8, y+8), view+' | '+label, fill='#12352e')
            canvas.paste(Image.open(paths[col]).convert('RGB').resize((w, h)), (col*w, y+caption))
    canvas.save(target)


def evaluate(source, candidate, manifest, baseline, generated, distilled, reloaded, output):
    out=Path(output);out.mkdir(parents=True, exist_ok=False)
    original=read_ply(source);saved=read_ply(candidate)
    if original.dtype!=saved.dtype or len(original)!=len(saved):raise ValueError('PLY schema changed')
    fields={name:bool(np.array_equal(original[name], saved[name])) for name in original.dtype.names}
    changed=[name for name, equal in fields.items() if not equal]
    if not changed or any(not n.startswith('f_dc_') for n in changed):raise ValueError('unexpected PLY edits')
    geometry_equal=geometry_hash(original)==geometry_hash(saved)
    if not geometry_equal:raise ValueError('saved geometry changed')
    spec=json.loads(Path(manifest).read_text())
    views=spec['views'];baseline=Path(baseline);generated=Path(generated)
    distilled=Path(distilled);reloaded=Path(reloaded);reload_checks=[]
    for view in views:
        name=view['id']+'.png';before=image(distilled/name);after=image(reloaded/name)
        error=float(np.max(np.abs(before-after)))
        if error>1/255+1e-6:raise ValueError('saved candidate render differs from optimized in-memory render')
        reload_checks.append({'view':view['id'],'max_reload_rgb_difference':error})
    pairs=[]
    for a_id,b_id in spec.get('consistency_pairs',[('courtyard_a','courtyard_b'),('courtyard_a','courtyard_c'),('ground_a','ground_b'),('north_a','north_b')]):
        a=next(v for v in views if v['id']==a_id);b=next(v for v in views if v['id']==b_id)
        src, dst=projection_pairs(a,b,reloaded);row={'from':a_id,'to':b_id,'matched_pixels':len(src)}
        for label, folder in [('baseline',baseline),('candidate',reloaded)]:
            first=image(folder/(a_id+'.png')).reshape(-1,3);second=image(folder/(b_id+'.png')).reshape(-1,3)
            row[label+'_synthetic_reprojection_l1']=float(np.abs(first[src]-second[dst]).mean()) if len(src) else None
        pairs.append(row)
    report={'saved_candidate':str(candidate),'bytes':Path(candidate).stat().st_size,'source_sha256':sha256(source),
        'candidate_sha256':sha256(candidate),'geometry_identical':geometry_equal,'changed_ply_fields':changed,
        'unchanged_ply_fields':[name for name,equal in fields.items() if equal],'reload_checks':reload_checks,
        'synthetic_reprojection':pairs,'depth_filter':'alpha > .99 and relative expected-depth error < .02; nearest pixel',
        'real_ground_truth_available':False,'accuracy_verified':False,'production_promoted':False,
        'limitations':['expected depth and RGB originate from the same PLY; consistency is not reality',
            'low-texture smoothing can lower reprojection error without recovering detail','manual review is still required']}
    (out/'acceptance.json').write_text(json.dumps(report,indent=2))
    condition=[(v['id'],[baseline/(v['id']+'.png'),generated/(v['id']+'_seed0.png'),reloaded/(v['id']+'.png')]) for v in views if v['split']=='condition']
    contact_sheet(condition,[('original PLY',None),('diffusion seed 0 / unverified',None),('saved 3D PLY / unverified',None)],out/'comparison.png')
    held=[(v['id'],[baseline/(v['id']+'.png'),reloaded/(v['id']+'.png')]) for v in views if v['split']=='consistency_only']
    contact_sheet(held,[('original PLY',None),('saved 3D PLY / unverified',None)],out/'adjacent_views.png')
    seed_rows=[(v['id'],[generated/(v['id']+f'_seed{s}.png') for s in (0,1,2)]) for v in views if v['split']=='condition']
    contact_sheet(seed_rows,[(f'seed {s} / unverified',None) for s in (0,1,2)],out/'seeds.png')
    print('BLUR_LAB_SAVED_PLY_AUDIT_COMPLETE',json.dumps(report),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('source','candidate','manifest','baseline','generated','distilled','reloaded','output'):p.add_argument('--'+name,required=True)
    a=p.parse_args();evaluate(**vars(a))
