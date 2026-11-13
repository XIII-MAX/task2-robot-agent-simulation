import importlib.util
import json
from pathlib import Path
import tempfile
import unittest


class TestLaunch(unittest.TestCase):
    def setUp(self):self.assertIsNotNone(importlib.util.find_spec('tools_v8.launch_demo'),'supervisor absent')
    def test_native_zero_exit_without_summary_is_failure(self):
        from tools_v8.launch_demo import check_summary
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(RuntimeError):check_summary(folder,'rule_fallback')
    def test_live_receipts_required_and_explicit_fallback_not_live(self):
        from tools_v8.launch_demo import check_summary
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'summary.json'
            p.write_text(json.dumps({'completed':True,'mode':'rule_fallback','model_live_verified':False}))
            self.assertTrue(check_summary(folder,'rule_fallback')['completed'])
            with self.assertRaises(RuntimeError):check_summary(folder,'live')
            p.write_text(json.dumps({'completed':True,'mode':'live','model_live_verified':False}))
            with self.assertRaises(RuntimeError):check_summary(folder,'live')

    def test_failure_marker_overrides_completed_summary(self):
        from tools_v8.launch_demo import check_summary
        with tempfile.TemporaryDirectory() as folder:
            (Path(folder)/'summary.json').write_text('{"completed":true,"mode":"rule_fallback"}')
            (Path(folder)/'failure.json').write_text('{"error":"final capture failed"}')
            with self.assertRaises(RuntimeError):check_summary(folder,'rule_fallback')


if __name__=='__main__':unittest.main()
