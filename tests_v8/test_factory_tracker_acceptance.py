"""Tracker-role evidence fixtures, never native/live execution evidence."""
import copy,unittest

def fixture():
 summary={'cooperation':{'fault':{'source':'U1'},'metrics':{'proposal':{'members':{'tracker':'U2'}}},'evidence':[{'tracker':'U1','epoch':2,'sim_time':10.},{'tracker':'U2','epoch':3,'sim_time':20.}]}}
 frames=[{'sim_time':t,'agents':{'U1':{'position':p},'U2':{'position':q}}} for t,p,q in [(0.,[-30,0,20],[30,0,22]),(10.,[0,0,20],[10,0,22]),(20.,[0,0,20],[0,0,22])]]
 events=[];actions=[]
 for actor,epoch,when in [('U1',2,10.),('U2',3,20.)]:
  proposal={'id':'P'+str(epoch),'epoch':epoch,'members':{'tracker':actor}}
  events.extend([{'event':'native_target_observation','agent_id':actor,'sim_time':when-.05,'observation':{'position':[0,0,.2],'ray_hit_path':'/World/Dynamic/T1'}},{'event':'cooperation_go','agent_id':actor,'sim_time':when-1.,'proposal':proposal}])
  actions.append({'name':'accept_team','agent_id':actor,'sim_time':when-2.,'args':{'proposal_id':proposal['id']}})
 return summary,events,actions,frames

class TestFactoryTrackerAcceptance(unittest.TestCase):
 def test_finder_and_backup_need_actual_search_on_station_sight_and_own_contract(self):
  from tools_v8.verify_cooperation_run import verify_factory_trackers
  summary,events,actions,frames=fixture();report=verify_factory_trackers(summary,events,actions,frames);self.assertEqual(set(report),{'U1','U2'})
  with self.assertRaises(ValueError):verify_factory_trackers(summary,events,actions[:1],frames)
  with self.assertRaises(ValueError):verify_factory_trackers(summary,[e for e in events if not(e['event']=='native_target_observation' and e['agent_id']=='U2')],actions,frames)
  bad=copy.deepcopy(frames)
  for row in bad:row['agents']['U2']['position']=[30,0,22]
  with self.assertRaises(ValueError):verify_factory_trackers(summary,events,actions,bad)
  bad=copy.deepcopy(events)
  for row in bad:
   if row['event']=='native_target_observation' and row['agent_id']=='U2':row['sim_time']=20.1
  with self.assertRaises(ValueError):verify_factory_trackers(summary,bad,actions,frames)
