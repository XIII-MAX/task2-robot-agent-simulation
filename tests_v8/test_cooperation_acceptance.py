import unittest
from tools_v8.verify_cooperation_run import check_summary
class TestAcceptance(unittest.TestCase):
    def test_rejects_fixture_even_when_completed(self):
        with self.assertRaisesRegex(ValueError,'native'):
            check_summary({'completed':True,'native_physics':False}, {'robots':['G'+str(i) for i in range(10)]}, live=False)
    def test_rejects_static_load(self):
        summary={'completed':True,'native_physics':True,'cooperation':{'metrics':{'hold_seconds':11,'hold_displacement':0}},'surface_guard':{'violations':0,'gaussian_body_violations':0},'target_audit':{'runtime_pose_writes':0,'support_violations':0},'communication':{'maximum_fanout':4}}
        with self.assertRaisesRegex(ValueError,'moving'):
            check_summary(summary, {'robots':['G'+str(i) for i in range(10)]},live=False)
