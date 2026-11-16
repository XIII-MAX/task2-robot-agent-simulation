import json,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
from closed_loop_v8.console import RunController

class TestCooperationConsole(unittest.TestCase):
    def test_live_snapshot_does_not_scan_protocol_history_and_replay_uses_recorded_state(self):
        with tempfile.TemporaryDirectory() as folder:
            project=Path(folder);run=project/'runs/platform_joint';root=run/'recording';root.mkdir(parents=True)
            cfg=project/'cfg.json';cfg.write_text('{}');index=project/'index.json';index.write_text(json.dumps({'scene_config':str(cfg)}))
            manifest={'scene':{'cooperation':{'hold_seconds':10}},'robots':['U1'],'mission':'joint','tasks':{}}
            (root/'manifest.json').write_text(json.dumps(manifest))
            snapshot={'actors':{'U1':{'received':True}},'frame':{'sim_time':7,'cooperation_mission':{'phase':'holding'}},'recorded_image':'frames/000210.jpg','recorded_cameras':{'U1':'frames/U1_000210.jpg'},'communications':[],'decision_count':12}
            (root/'public_snapshot.json').write_text(json.dumps(snapshot))
            (root/'frames.jsonl').write_text(json.dumps({'sim_time':1,'image':'frames/000030.jpg','public_state':dict(snapshot,frame={'sim_time':1})})+'\n')
            c=RunController(project,index,project/'private.json');c.current=run
            with patch.object(c.cache,'read',side_effect=AssertionError('live must not scan history')):
                live=c.state();self.assertEqual(live['frame']['sim_time'],7);self.assertIn('U1',live['images'])
            replay=c.state(at=1);self.assertEqual(replay['frame']['sim_time'],1);self.assertTrue(replay['replay'])
