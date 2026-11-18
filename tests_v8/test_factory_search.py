import unittest
from closed_loop_v8.cooperation import CooperativeActor

class Log:
 def write(self,**row):pass

class TestFactorySearch(unittest.TestCase):
 def test_unselected_ground_robot_continues_own_search_but_member_accepts_first(self):
  fleet={'G1':'ground','G2':'ground','G3':'ground','G4':'ground','U1':'aerial'}
  cfg={'exploration':{'continue_unselected_ground_search':True,'continue_unselected_aerial_search':True,'sectors':[{'id':'g','kind':'ground','position':[25,0]}]}}
  r=CooperativeActor('G4','ground',fleet,cfg,Log());r.started=True;r.volunteered=True;r.advance(0,{'position':[0,0,0],'velocity':[0,0,0]},None);r.known_target={'position':[100,0,0],'sim_time':0};r.leader='G1'
  self.assertEqual(r.model_request(3)['tool'],'select_search_sector')
  r.search.select('g',{'owner':'G4','response_id':'private-search'},3.)
  command=r.advance(3.,{'position':[0,0,0],'velocity':[0,0,0]},None)
  self.assertEqual(command['skill'],'move');self.assertEqual(command['target'],[25,0])
  r._adopt({'id':'p','epoch':2,'leader':'G1','members':{'tracker':'U1','blocker_0':'G1','blocker_1':'G2','blocker_2':'G4'}})
  self.assertEqual(r.model_request(4)['tool'],'accept_team');self.assertFalse(r.continue_search())
  self.assertEqual(r.advance(4.,{'position':[0,0,0],'velocity':[0,0,0]},None)['skill'],'hold')
