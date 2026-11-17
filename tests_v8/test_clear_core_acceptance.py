import unittest

class TestClearCoreAcceptance(unittest.TestCase):
 def test_one_report_responder_cannot_satisfy_the_two_responder_gate(self):
  from tools_v8.verify_cooperation_run import verify_report_approaches
  event={'agent_id':'U1','sim_time':1,'own_position':[200,0,200],'target':{'position':[0,0,0]}}
  with self.assertRaises(ValueError):verify_report_approaches([event],[{'sim_time':5,'agents':{'U1':{'position':[20,0,200]}}}])
 def test_two_model_receipts_without_two_physical_approaches_are_insufficient(self):
  from tools_v8.verify_cooperation_run import verify_report_approaches
  events=[{'agent_id':a,'sim_time':1,'own_position':[200,0,200],'target':{'position':[0,0,0]}} for a in ('U1','U2')]
  frames=[{'sim_time':5,'agents':{'U1':{'position':[20,0,200]},'U2':{'position':[200,0,202]}}}]
  with self.assertRaises(ValueError):verify_report_approaches(events,frames)
  frames[0]['agents']['U2']['position']=[40,0,202];self.assertEqual(set(verify_report_approaches(events,frames)),{'U1','U2'})
 def test_larger_display_box_without_distributed_air_operations_cannot_pass(self):
  from tools_v8.verify_cooperation_run import verify_clear_core
  manifest={'scene':{'starts':{'U1':[0,0,200],'U2':[5,0,202],'U3':[10,0,204]},'cooperation':{'exploration':{'clear_core':{'clear_core_bounds':[-400,300,-200,200],'tiles':[{'bounds':[-400,300,-200,200]}]},'sectors':[]}}}}
  with self.assertRaisesRegex(ValueError,'distributed'):
   verify_clear_core({},manifest,[],[],[])
