import copy,unittest

def fixture():
 starts={'G1':[0,0,0],'G2':[600,0,0],'G3':[0,250,0],'G4':[600,250,0],'G5':[300,250,0]};target=[300,0]
 manifest={'scene':{'starts':starts,'cooperation':{'arena':{'center':target},'exploration':{'factory_ground':{'scope':'modeled roads'}}}}}
 summary={'search_mission':{'discovery':{'sim_time':10.,'search_before_detection':{a:{'distance':12.} for a in starts}}},'cooperation':{'metrics':{'proposal':{'members':{'tracker':'U1','blocker_0':'G1','blocker_1':'G2','blocker_2':'G3'}}}}}
 events=[{'event':'search_sector_visited','agent_id':a,'sim_time':9.} for a in ['G1','G2','G3']]
 events.extend({'event':'search_sector_visited','agent_id':a,'sim_time':20.} for a in ['G4','G5'])
 frames=[]
 for t in [10,20,30]:
  u=(t-10)/20;agents={a:{'position':[(1-u)*p[0]+u*300,(1-u)*p[1],0]} for a,p in starts.items()};frames.append({'sim_time':t,'agents':agents})
 return summary,manifest,events,frames

class TestFactoryAcceptance(unittest.TestCase):
 def test_acceptance_demands_spread_far_target_and_three_physical_approaches(self):
  from tools_v8.verify_cooperation_run import verify_factory_ground
  s,m,e,f=fixture();report=verify_factory_ground(s,m,e,f);self.assertEqual(len(report['long_range_ground_responders']),3)
  bad=copy.deepcopy(m);bad['scene']['starts']['G1']=[300,1,0]
  with self.assertRaises(ValueError):verify_factory_ground(s,bad,e,f)
  bad=copy.deepcopy(f)
  for row in bad:row['agents']['G3']['position']=list(m['scene']['starts']['G3'])
  with self.assertRaises(ValueError):verify_factory_ground(s,m,e,bad)
  bad=copy.deepcopy(s);bad['search_mission']['discovery']['search_before_detection']['G5']['distance']=0
  with self.assertRaises(ValueError):verify_factory_ground(bad,m,e,f)
  with self.assertRaises(ValueError):verify_factory_ground(s,m,[v for v in e if v['sim_time']<10],f)
  bad=copy.deepcopy(f)
  for row in bad:row['agents']['G5']['position']=list(m['scene']['starts']['G5'])
  with self.assertRaises(ValueError):verify_factory_ground(s,m,e,bad)
