"""Analyze all scene tiles without repeated model initialization; retain failures."""
import argparse
import json
import os
from pathlib import Path
import time
import numpy as np
from tools_v8.analyze_scene_stereo import run as analyze_tile
from closed_loop_v8.scene_automation import estimate_scale


def run(index_path,capture,wait=False):
    index=json.loads(Path(index_path).read_text());root=Path(capture);records=[];objects=[];started=time.monotonic()
    for tile in sorted(index['tiles'],key=lambda t:-t['point_count']):
        folder=root/tile['tile_id']
        try:
            deadline=time.monotonic()+900
            while wait and not (folder/'capture.json').exists():
                if (root/'failure.json').exists() or time.monotonic()>deadline:raise RuntimeError('capture missing or failed')
                time.sleep(1)
            if not (folder/'auto_geometry_report.json').exists():analyze_tile(folder,'/home/dataset-assist-0/runtime/scene-tools/yolo11n-seg.pt')
            report=json.loads((folder/'auto_geometry_report.json').read_text())
            for obj in report['independent_cars']:objects.append(dict(obj,tile_id=tile['tile_id']))
            records.append({'tile_id':tile['tile_id'],'status':'analyzed','objects':len(report['independent_cars'])})
        except Exception as exc:
            records.append({'tile_id':tile['tile_id'],'status':'failed','error_type':type(exc).__name__,'error':str(exc)[:180]})
        print('FULL_TILE_ANALYZED',len(records),len(index['tiles']),round(time.monotonic()-started,1),flush=True)
        (root/'analysis_progress.json').write_text(json.dumps({'records':records,'candidate_objects':len(objects)},indent=2))
    # Robust consensus may remove grossly partial/outlier vehicle reconstructions.
    scale_candidates=np.array([4.5/o['length_source'] for o in objects]);consensus=[]
    if len(objects):
        best=max(scale_candidates,key=lambda s:np.sum(np.abs(scale_candidates/s-1)<.22))
        consensus=[o for o,s in zip(objects,scale_candidates) if abs(s/best-1)<.22]
    try:evidence=estimate_scale(sorted(consensus,key=lambda o:-o['confidence']))
    except ValueError as exc:evidence={'status':'insufficient_evidence','reason':str(exc),'metric_calibrated':False}
    result={'scene_id':index['scene_id'],'expected_tiles':len(index['tiles']),'records':records,
            'candidate_objects':len(objects),'consensus_objects_before_dedup':len(consensus),'scale_evidence':evidence,
            'objects':objects,'wall_seconds':time.monotonic()-started}
    (root/'full_analysis.json').write_text(json.dumps(result,indent=2));print('FULL_ANALYSIS_COMPLETE',json.dumps({k:v for k,v in result.items() if k not in ('records','objects')}),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--index',required=True);p.add_argument('--capture',required=True);p.add_argument('--wait',action='store_true');a=p.parse_args();run(a.index,a.capture,a.wait)
