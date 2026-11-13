"""Offline, strict acceptance from native recordings and live action receipts."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import numpy as np
from PIL import Image


def verify(run,output,llm_config=None):
    root=Path(run);summary=json.loads((root/'summary.json').read_text());manifest=json.loads((root/'manifest.json').read_text())
    if (root/'failure.json').exists():raise ValueError('run contains a failure marker')
    actors=set(manifest['robots']);assert len(actors)>=10
    assert summary['completed'] is True and summary['model_live_verified'] is True
    assert summary['mode']=='live' and manifest['nurec_volumes']>0
    assert set(summary['live_evidence']['agents_with_action_receipts'])==actors
    assert all(n>0 for n in summary['model_calls'].values())
    assert summary['agent_decision_failures']==0 and all(a['status']=='succeeded' for a in summary['actions'])
    events=[json.loads(s) for s in (root/'events.jsonl').read_text().splitlines()]
    assert not any(e['event'] in ('model_error','agent_decision_error') for e in events)
    assert not any(e['result'].get('status') in ('failed','rejected') for e in events if e['event']=='skill_requested')
    frames=[json.loads(s) for s in (root/'frames.jsonl').read_text().splitlines()];assert len(frames)>10
    assert all(set(f['agents'])==actors for f in frames)
    assert all(a['sim_time']<b['sim_time'] for a,b in zip(frames,frames[1:]))
    first=frames[0]['agents'];displacement={a:max(float(np.linalg.norm(np.array(f['agents'][a]['position'][:2])-first[a]['position'][:2])) for f in frames) for a in actors}
    assert min(displacement.values())>.5
    for f in frames:
        for image in [f['image'],*f['cameras'].values()]:assert (root/image).is_file() and (root/image).stat().st_size>0
    for f in [frames[0],frames[len(frames)//2],frames[-1]]:
        rgb=np.asarray(Image.open(root/f['image']));assert rgb.mean()>5 and rgb.std()>5
    guard=summary['surface_guard'];assert guard['checked_frames']>0 and guard['violations']==0
    assert guard['gaussian_body_guard_enabled'] and guard['gaussian_body_violations']==0
    assert summary['peer_guard']['ground_minimum_separation_m']>.85 and summary['peer_guard']['aerial_minimum_separation_m']>.2
    secret_checked=False
    if llm_config:
        from closed_loop_v8.model_config import ModelConfig
        settings=ModelConfig.load(llm_config);texts=[(root/p).read_text() for p in ['events.jsonl','summary.json','manifest.json','frames.jsonl']]
        for profile in settings.profiles.values():
            key=profile.api_key or os.environ.get(profile.api_key_env,'')
            if len(key)>7:assert all(key not in value for value in texts),'credential appeared in recorded evidence'
        secret_checked=True
    counts=Counter(e['event'] for e in events)
    result={'passed':True,'source_run':str(root.resolve()),'physical_robot_count':len(actors),
            'ground_robots':sum(a.startswith('G') for a in actors),'aerial_robots':sum(a.startswith('U') for a in actors),
            'model_live_verified':True,'model_responses':counts['model_response'],'model_request_attempts':sum(summary['model_calls'].values()),
            'successful_actions':len(summary['actions']),'a2a_deliveries':counts['a2a_neighbor_message'],
            'recorded_frames':len(frames),'maximum_xy_displacement_from_recorded_frames_m':displacement,
            'distance_traveled_m':summary['distance_traveled'],'surface_guard':guard,'peer_guard':summary['peer_guard'],
            'sim_time':summary['sim_time'],'credential_absence_checked':secret_checked,
            'scope':'Recorded ten-robot routes only; no claim of measured scale or complete physical validation of unknown scene regions'}
    Path(output).write_text(json.dumps(result,indent=2));print('FULL_FLEET_LIVE_VERIFIED',json.dumps(result),flush=True);return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--output',required=True);p.add_argument('--llm-config')
    a=p.parse_args();verify(a.run,a.output,a.llm_config)
