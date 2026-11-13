import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np


class TestRecording(unittest.TestCase):
    def setUp(self):self.assertIsNotNone(importlib.util.find_spec('closed_loop_v8.recording'),'recording absent')
    def test_actual_frames_are_matched_to_monotonic_metadata(self):
        from closed_loop_v8.recording import Recorder
        with tempfile.TemporaryDirectory() as folder:
            recorder=Recorder(folder,'rule_fallback')
            rgb=np.full((12,16,3),100,np.uint8)
            recorder.write(rgb,{'frame':1,'sim_time':.1,'agents':{'G1':{'position':[1,2,0]}}})
            with self.assertRaises(ValueError):recorder.write(rgb,{'frame':1,'sim_time':.1})
            recorder.close()
            lines=[json.loads(x) for x in (Path(folder)/'frames.jsonl').read_text().splitlines()]
            self.assertEqual(len(lines),1);self.assertEqual(lines[0]['mode'],'rule_fallback')
            self.assertEqual(lines[0]['agents']['G1']['position'],[1,2,0])
            self.assertTrue((Path(folder)/lines[0]['image']).is_file())
    def test_black_or_wrong_shaped_frames_are_not_valid_evidence(self):
        from closed_loop_v8.recording import Recorder
        with tempfile.TemporaryDirectory() as folder:
            recorder=Recorder(folder,'mock')
            with self.assertRaises(ValueError):recorder.write(np.zeros((12,16,3),np.uint8),{'frame':1,'sim_time':.1})
            recorder.close()

    def test_follow_frame_and_nonfinite_metadata_cannot_be_recorded(self):
        from closed_loop_v8.recording import Recorder
        with tempfile.TemporaryDirectory() as folder:
            r=Recorder(folder,'rule_fallback');rgb=np.full((12,16,3),100,np.uint8)
            with self.assertRaises(ValueError):r.write(rgb,{'frame':1,'sim_time':.1},{'U1':np.zeros_like(rgb)})
            with self.assertRaises(ValueError):r.write(rgb,{'frame':1,'sim_time':.1,'position':[float('nan'),0,0]})
            r.close();self.assertEqual((Path(folder)/'frames.jsonl').read_text(),'')


if __name__=='__main__':unittest.main()
