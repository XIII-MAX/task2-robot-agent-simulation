import unittest
from closed_loop_v8.cooperation import CooperativeActor

FLEET={**{'U'+str(i):'aerial' for i in range(1,5)},'G1':'ground','G2':'ground','G3':'ground'}
class Log:
 def write(self,**row):pass
def receipt(a):return {'owner':a,'mode':'mock','response_id':'UNIT_ONLY'}
def own(a,x):return {'id':a,'kind':'aerial','position':[x,0,200],'velocity':[0,0,0]}
def actor(a,x):
 cfg={'minimum_lock_seconds':1.,'exploration':{'continue_unselected_aerial_search':True,'response_candidate_count':2,'response_bid_grace_seconds':2.,'sectors':[{'id':'s1','kind':'aerial','position':[420,0,200]},{'id':'s2','kind':'aerial','position':[440,0,200]}]}}
 r=CooperativeActor(a,'aerial',FLEET,cfg,Log());r.started=True;r.volunteered=True;r.start_receipt=receipt(a);r.advance(0,own(a,x),None)
 return r
def report(r):
 r.receive({'id':'report','source':'G1','kind':'CFP','sent_at':0,'ttl':5,'body':{'target':{'id':'T1','position':[0,0,0],'sim_time':0}}},0)
 for i,distance in enumerate([100.,110.,300.,400.],1):
  r.receive({'id':'bid'+str(i),'source':'U'+str(i),'kind':'BID','sent_at':0,'ttl':5,'body':{'kind':'aerial','costs':{'tracker':None},'approach_distance':distance}},0)

class TestClearCoreResponse(unittest.TestCase):
 def test_report_requires_own_model_approach_and_does_not_grant_tracker_lock(self):
  r=actor('U1',100);self.assertEqual(r.model_request(0)['tool'],'select_search_sector');report(r)
  self.assertIsNone(r.model_request(1))
  request=r.model_request(3);self.assertEqual(request['tool'],'approach_report')
  with self.assertRaises(ValueError):r.apply_model_call('approach_report',{},receipt('U2'),3)
  r.apply_model_call('approach_report',{},receipt('U1'),3)
  cmd=r.advance(3.1,own('U1',100),None);self.assertEqual(cmd['target'],[0,0,200]);self.assertEqual(cmd['origin']['owner'],'U1');self.assertIsNone(r._costs()['tracker'])
 def test_far_unselected_drone_keeps_model_selected_exploration_after_report(self):
  r=actor('U4',400);report(r);self.assertEqual(r.model_request(3)['tool'],'select_search_sector')
  r.apply_model_call('select_search_sector',{'sector_id':'s1'},receipt('U4'),3)
  cmd=r.advance(3.1,own('U4',400),None);self.assertEqual(cmd['role'],'search');self.assertEqual(cmd['target'][:2],[420,0])
 def test_quarantined_tracker_cannot_consume_a_response_candidate_slot(self):
  r=actor('U3',300);report(r);r.quarantine['U1']=20.
  self.assertEqual(r.model_request(3)['tool'],'approach_report')
 def test_contract_acceptance_takes_precedence_over_background_exploration(self):
  r=actor('U4',400);report(r);r.leader='G1';r._adopt({'id':'p','epoch':2,'leader':'G1','members':{'tracker':'U4','blocker_0':'G1','blocker_1':'G2','blocker_2':'G3'}})
  self.assertEqual(r.model_request(3)['tool'],'accept_team')
 def test_accepted_contract_is_not_replaced_by_report_approach(self):
  r=actor('U1',100);report(r);r.leader='G1';r._adopt({'id':'p','epoch':2,'leader':'G1','members':{'tracker':'U1','blocker_0':'G1','blocker_1':'G2','blocker_2':'G3'}});r.accepted=True
  self.assertIsNone(r.model_request(3))
 def test_lost_bid_updates_do_not_promote_every_unselected_scout(self):
  r=actor('U4',400);report(r);r.apply_model_call('select_search_sector',{'sector_id':'s1'},receipt('U4'),3)
  self.assertEqual(r.response_candidates(),['U1','U2'])
  cmd=r.advance(9,own('U4',400),None)
  self.assertEqual(cmd['role'],'search');self.assertEqual(r.response_candidates(),['U1','U2'])
 def test_partial_initial_bid_view_cannot_elect_only_self(self):
  r=actor('U4',400);r.receive({'id':'report','source':'G1','kind':'CFP','sent_at':0,'ttl':5,'body':{'target':{'id':'T1','position':[0,0,0],'sim_time':0}}},0)
  self.assertEqual(r.response_candidates(),[]);self.assertEqual(r.model_request(3)['tool'],'select_search_sector')
