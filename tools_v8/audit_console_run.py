"""Validate operator task propagation and viewer isolation from native records."""
import argparse
import json
from pathlib import Path
from PIL import Image


def audit(run,viewer_url=None):
    root=Path(run);m=json.loads((root/'manifest.json').read_text())
    events=[json.loads(s) for s in (root/'events.jsonl').read_text().splitlines()]
    received={e['agent_id']:e['task'] for e in events if e['event']=='task_received'}
    observed={a:[e['observation']['task'] for e in events if e['event']=='agent_observation' and e['agent_id']==a] for a in m['robots']}
    assert received==m['tasks'] and set(received)==set(m['robots'])
    for actor,task in received.items():
        assert task['mission']==m['mission'] and observed[actor] and all(o==task for o in observed[actor])
    frames=[json.loads(s) for s in (root/'frames.jsonl').read_text().splitlines()]
    resolution=Image.open(root/frames[-1]['image']).size
    assert list(resolution)==m['scene']['resolution']
    result={'passed':True,'run':str(root),'original_mission_received_by':sorted(received),
            'all_model_observations_contain_exact_received_task':True,'source_resolution':resolution,
            'follow_resolution':Image.open(root/frames[-1]['cameras']['G1']).size,
            'interactive_view':m['scene'].get('interactive_view',False),
            'recorded_camera_eye':m['scene']['camera_eye'],'recorded_camera_target':m['scene']['camera_target']}
    if viewer_url:
        from urllib.request import urlopen
        with urlopen(viewer_url.rstrip('/')+'/snapshot',timeout=12) as response:current=json.load(response)['agents']
        summary=json.loads((root/'summary.json').read_text())
        for actor in m['robots']:
            assert current[actor]['position']==summary['final_states'][actor]['position'],'inspection changed physical pose'
        result['inspection_preserves_exact_final_physical_positions']=True
    (root.parent/'console_acceptance.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps(result,ensure_ascii=False))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--viewer-url');a=p.parse_args();audit(a.run,a.viewer_url)
