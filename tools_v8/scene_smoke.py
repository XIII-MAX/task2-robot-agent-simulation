"""Render the actual 4M Gaussian NuRec asset together with physical robots."""
import json
from pathlib import Path
from closed_loop_v8.isaac_adapter import IsaacAdapter

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--config');args=p.parse_args()
    out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
    cfg={'scene_usd':'/home/dataset-assist-0/datasets/derived/scene001_nurec/scene001.usdz',
         'scene_translation':[0,0,2.5],'starts':{'G1':[-2,-1,.27],'U1':[0,-1,3.]},
         'camera_eye':[10,-14,12],'camera_target':[0,0,2.],'resolution':[1280,720]}
    if args.config:cfg=json.loads(Path(args.config).read_text())
    adapter=IsaacAdapter(cfg,out)
    try:
        for _ in range(60):adapter.tick()
        adapter.capture(out/'scene_overview.png');adapter.capture(out/'ground_follow.png','G1');adapter.capture(out/'drone_follow.png','U1')
        adapter.stage.Export(str(out/'scene_debug.usda'))
        (out/'config.json').write_text(json.dumps(cfg,indent=2))
        print('SCENE_SMOKE_RENDERED',flush=True)
    finally:adapter.close()
