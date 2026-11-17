import unittest
from closed_loop_v8.exploration import SearchState,perspective_visible

FLEET={'G1':'ground','G2':'ground','U1':'aerial'}
SETTINGS={'sectors':[{'id':'s1','kind':'ground','position':[5,0]},{'id':'s2','kind':'ground','position':[0,5]},{'id':'u1','kind':'aerial','position':[5,5,20]}],'lease_seconds':10,'arrival_tolerance':.7}
def own(a='G1',p=(0,0,.25)):return {'id':a,'kind':FLEET[a],'position':list(p)}
def receipt(a):return {'owner':a,'mode':'mock','response_id':'TEST_ONLY'}

class TestExploration(unittest.TestCase):
 def test_private_candidates_have_no_target_or_peer_truth(self):
  a=SearchState('G1','ground',FLEET,SETTINGS,lambda *x:None);a.advance(0,own());c=a.candidates(0)
  self.assertEqual({x['id'] for x in c},{'s1','s2'});self.assertNotIn('target',str(c));self.assertFalse(a.visited)
  b=SearchState('G2','ground',FLEET,SETTINGS,lambda *x:None);a.visited.add('s1');self.assertNotIn('s1',b.visited)
 def test_visit_requires_actual_arrival_and_own_receipt(self):
  messages=[];a=SearchState('G1','ground',FLEET,SETTINGS,lambda k,b:messages.append((k,b)));a.advance(0,own())
  with self.assertRaises(ValueError):a.select('s1',receipt('G2'),0)
  a.select('s1',receipt('G1'),0);a.advance(2,own());self.assertNotIn('s1',a.visited)
  a.advance(3,own(p=(5,0,.25)));self.assertIn('s1',a.visited);self.assertIsNone(a.goal);self.assertEqual(messages[-1][0],'SEARCH_REPORT')
 def test_simultaneous_claim_conflict_and_expiry_are_local(self):
  events=[];a=SearchState('G1','ground',FLEET,SETTINGS,lambda k,b:events.append((k,b)));b=SearchState('G2','ground',FLEET,SETTINGS,lambda *x:None)
  a.advance(0,own());b.advance(0,own('G2'));a.select('s1',receipt('G1'),0);b.select('s1',receipt('G2'),0)
  message={'source':'G1','kind':events[0][0],'body':events[0][1]};b.receive(message,.1)
  self.assertIsNone(b.goal);self.assertNotIn('s1',{x['id'] for x in b.candidates(.1)})
  self.assertIn('s1',{x['id'] for x in b.candidates(11)})
 def test_expired_or_forged_report_cannot_claim_a_visit(self):
  a=SearchState('G1','ground',FLEET,SETTINGS,lambda *x:None);a.advance(0,own())
  a.receive({'source':'outsider','kind':'SEARCH_REPORT','body':{'sector_id':'s1'}},1);self.assertFalse(a.visited)
 def test_ground_frustum_rejects_behind_and_far_target(self):
  self.assertTrue(perspective_visible([0,0,1],[1,0,0],[8,0,.2],15,18))
  self.assertFalse(perspective_visible([0,0,1],[1,0,0],[-1,0,.2],15,18))
  self.assertFalse(perspective_visible([0,0,1],[1,0,0],[30,0,.2],15,18))

class TestActorSearch(unittest.TestCase):
 def test_real_model_must_select_a_sector_before_search_motion(self):
  from closed_loop_v8.cooperation import CooperativeActor
  class Log:
   def write(self,**kwargs):pass
  a=CooperativeActor('G1','ground',FLEET,{'exploration':SETTINGS},Log());a.advance(0,own(),None);a.apply_model_call('begin_search',{},receipt('G1'),0)
  self.assertEqual(a.model_request(0)['tool'],'select_search_sector')
  a.apply_model_call('select_search_sector',{'sector_id':'s1'},receipt('G1'),0)
  self.assertEqual(a.advance(.1,own(),None)['target'],[5,0])
 def test_tracker_bid_requires_continuous_native_lock(self):
  from closed_loop_v8.cooperation import CooperativeActor
  class Log:
   def write(self,**kwargs):pass
  a=CooperativeActor('U1','aerial',FLEET,{'minimum_lock_seconds':1.},Log());a.started=True
  for t in (0,.1):a.advance(t,own('U1',(0,0,20)),{'position':[1,1,.2],'sim_time':t})
  self.assertIsNone(a._costs().get('tracker'))
  for i in range(2,13):a.advance(i*.1,own('U1',(0,0,20)),{'position':[1,1,.2],'sim_time':i*.1})
  self.assertIsNotNone(a._costs().get('tracker'))

class TestSearchAltitude(unittest.TestCase):
 def test_aerial_search_keeps_its_own_initial_flight_level(self):
  a=SearchState('U1','aerial',FLEET,SETTINGS,lambda *x:None);a.advance(0,own('U1',(0,0,24)))
  a.select('u1',receipt('U1'),0);self.assertEqual(a.command()['target'][2],24)

class TestWideRadio(unittest.TestCase):
 def test_pending_duplicate_recipients_do_not_consume_remote_relay_slots(self):
  from closed_loop_v8.cooperation import LocalRouter
  fleet={**{'U'+str(i):'aerial' for i in range(1,6)},**{'G'+str(i):'ground' for i in range(1,6)}}
  class Log:
   def write(self,**kwargs):pass
  class Peer:
   def __init__(self):self.messages=[]
   def receive(self,m,t):self.messages.append(m)
  peers={a:Peer() for a in fleet};states={a:{'position':[i*.2,0,200]} for i,a in enumerate(fleet) if a.startswith('U')}
  states.update({a:{'position':[x,0,0]} for a,x in zip(('G1','G2','G3','G4','G5'),(45,1,2,46,35))})
  router=LocalRouter(fleet,Log(),radius=40,max_neighbors=4)
  router.publish('U2',[{'id':'remote-obs','source':'U2','kind':'OBS','sent_at':0,'ttl':5,'body':{'members':['U2','G2','G3','G4']}}],states,0)
  for i in range(1,12):router.deliver(peers,states,i*.1)
  self.assertEqual(len(peers['G4'].messages),1);self.assertLessEqual(router.maximum_fanout,4)
  self.assertEqual(router.deliveries,len(fleet)-1)
 def test_dense_air_cluster_preserves_a_ground_bridge_with_four_neighbors(self):
  from closed_loop_v8.cooperation import LocalRouter
  fleet={**{'U'+str(i):'aerial' for i in range(1,6)},**{'G'+str(i):'ground' for i in range(1,6)}}
  class Log:
   def write(self,**kwargs):pass
  class Peer:
   def __init__(self):self.messages=[]
   def receive(self,m,t):self.messages.append(m)
  peers={a:Peer() for a in fleet};states={a:{'position':[int(a[1:])*.2,0,200]} if a.startswith('U') else {'position':[15+int(a[1:])*3,0,0]} for a in fleet};router=LocalRouter(fleet,Log(),radius=40,max_neighbors=4)
  m={'id':'data','source':'U1','kind':'OBS','sent_at':0,'ttl':5,'body':{}}
  router.publish('U1',[m],states,0)
  for i in range(1,12):router.deliver(peers,states,i*.1)
  self.assertTrue(peers['G1'].messages);self.assertLessEqual(router.maximum_fanout,4)
 def test_bridge_forwards_to_distant_same_kind_peer(self):
  from closed_loop_v8.cooperation import LocalRouter
  fleet={**{'U'+str(i):'aerial' for i in range(1,6)},'G1':'ground','G2':'ground'}
  class Log:
   def write(self,**kwargs):pass
  class Peer:
   def __init__(self):self.messages=[]
   def receive(self,m,t):self.messages.append(m)
  peers={a:Peer() for a in fleet};states={a:{'position':[int(a[1:])*.2,0,200]} for a in fleet if a.startswith('U')};states.update(G1={'position':[8,0,0]},G2={'position':[35,0,0]});router=LocalRouter(fleet,Log(),radius=40,max_neighbors=4)
  m={'id':'data','source':'U1','kind':'OBS','sent_at':0,'ttl':5,'body':{'members':['U1','G1','G2']}}
  router.publish('U1',[m],states,0)
  for i in range(1,12):router.deliver(peers,states,i*.1)
  self.assertTrue(peers['G2'].messages);self.assertLessEqual(router.maximum_fanout,4)


class TestPublicContract(unittest.TestCase):
 def test_old_nonmember_view_cannot_select_the_previous_tracking_camera(self):
  from closed_loop_v8.cooperation_run import latest_proposal
  old={'id':'old','epoch':2,'members':{'tracker':'U2'}};new={'id':'new','epoch':3,'members':{'tracker':'U3'}}
  self.assertEqual(latest_proposal({'G1':{'proposal':old},'G2':{'proposal':new}}),new)
