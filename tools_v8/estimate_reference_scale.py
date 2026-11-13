"""Compute scene-local scale from immutable stereo measurement reports."""
import argparse
import json
from pathlib import Path
from closed_loop_v8.scale_references import reference_scale_consensus,require_scene_scale


def run(capture,output,measurement_log=None,identity_review=None):
    root=Path(capture);meta=json.loads((root/'capture.json').read_text())
    if measurement_log:
        views=[json.loads(line.split('STEREO_GEOMETRY ',1)[1]) for line in Path(measurement_log).read_text().splitlines() if line.startswith('STEREO_GEOMETRY ')]
    else:views=json.loads((root/'auto_geometry_report.json').read_text())['views']
    measurements=[dict(c,capture=str(root.resolve())) for v in views for c in v['cars']]
    result=reference_scale_consensus(measurements,meta['source_ply_sha256'])
    if not identity_review:raise ValueError('explicit reference identity review record required; vehicle detector labels alone are not enough')
    review=json.loads(Path(identity_review).read_text())
    if review.get('source_ply_sha256')!=meta['source_ply_sha256'] or Path(review.get('capture','')).resolve()!=root.resolve():raise ValueError('reference identity review/source mismatch')
    result.update(capture=str(root.resolve()),measurement_log=str(Path(measurement_log).resolve()) if measurement_log else None,identity_review=review)
    require_scene_scale(result,meta['source_ply_sha256']);Path(output).write_text(json.dumps(result,indent=2))
    print('SAME_SCENE_SCALE',json.dumps({k:v for k,v in result.items() if k!='objects'}),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--capture',required=True);p.add_argument('--output',required=True);p.add_argument('--measurement-log');p.add_argument('--identity-review',required=True)
    a=p.parse_args();run(a.capture,a.output,a.measurement_log,a.identity_review)
