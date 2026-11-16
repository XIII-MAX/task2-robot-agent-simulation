"""Protocol/geometry unit fixtures only, never native or live-model evidence."""
import copy,math,unittest
from closed_loop_v8.cooperation import CooperativeActor,ContainmentJudge,LocalRouter,formation_goal


FLEET={'U1':'aerial','U2':'aerial','G1':'ground','G2':'ground','G3':'ground'}
MEMBERS={'tracker':'U1','blocker_0':'G1','blocker_1':'G2','blocker_2':'G3'}
class Log:
    def __init__(self):self.rows=[]
    def write(self,**row):self.rows.append(row)
def receipt(actor):return {'owner':actor,'mode':'mock','response_id':'UNIT_ONLY-'+actor}
def state(actor,position):return {'id':actor,'kind':FLEET[actor],'position':list(position),'velocity':[0.,0.,0.]}
def proposal():return {'id':'C1:1:U1','epoch':1,'leader':'U1','members':copy.deepcopy(MEMBERS)}
def snapshots(age=.1):return {a:{'id':a,'phase':'running','proposal':proposal(),'tracker_age':age} for a in MEMBERS.values()}
def positions(target):
    return {a:state(a,[0,0,20] if role=='tracker' else [*formation_goal(target,role,1.8),.25]) for role,a in MEMBERS.items()}

class TestCooperation(unittest.TestCase):
    def simulate(self,missing_accept=None,fault=False):
        log=Log();cfg={'hold_seconds':10.,'minimum_target_displacement':.25};actors={a:CooperativeActor(a,k,FLEET,cfg,log) for a,k in FLEET.items()}
        router=LocalRouter(FLEET,log,max_neighbors=3);judge=ContainmentJudge(cfg);injected=False;first_go=None;result={}
        for n in range(600):
            t=n*.1;target=[.04*t,0,.2];states=positions(target);states['U2']=state('U2',[2,2,22])
            router.deliver(actors,states,t)
            for a,actor in actors.items():
                visible={'id':'T1','position':target,'sim_time':t,'source':'UNIT_ONLY'} if a.startswith('U') else None
                actor.advance(t,states[a],visible);request=actor.model_request(t)
                if request:
                    name=request['tool'];args={}
                    if name=='propose_team':
                        air='U2' if 'U1' in request['observation']['quarantined_trackers'] else 'U1';args=dict(MEMBERS,tracker=air)
                    elif name in ('accept_team','commit_team'):args={'proposal_id':actor.proposal['id']}
                    if not (a==missing_accept and name=='accept_team'):actor.apply_model_call(name,args,receipt(a),t)
                router.publish(a,actor.drain_outbox(),states,t)
            views={a:x.snapshot() for a,x in actors.items()};result=judge.update(t,states,target,views)
            if result['enclosed'] and first_go is None:first_go=t
            if fault and first_go is not None and t-first_go>=3 and not injected:
                router.drop_observations_from['U1']=t+15;injected=True
            if result['complete']:break
        return result,actors,log,router

    def test_full_private_actor_protocol_requires_acceptances_and_recovers_by_new_tracker(self):
        result,actors,log,router=self.simulate(fault=True)
        self.assertTrue(result['complete']);self.assertEqual(result['proposal']['members']['tracker'],'U2')
        self.assertGreater(actors['G1'].pause_count,0);self.assertGreaterEqual(actors['G1'].go_count,2)
        self.assertGreater(router.drops,0)

    def test_physical_presence_does_not_replace_a_member_accepting_the_contract(self):
        result,actors,_,_=self.simulate(missing_accept='G3')
        self.assertFalse(result['complete']);self.assertEqual(actors['G1'].go_count,0)

    def test_judge_requires_all_roles_fresh_tracking_and_moving_target(self):
        judge=ContainmentJudge({'hold_seconds':10.,'radius':1.8,'position_tolerance':.35,'max_target_age':1.})
        for t in range(12):
            target=[.04*t,0,.2];result=judge.update(t,positions(target),target,snapshots())
        self.assertTrue(result['complete']);self.assertGreaterEqual(result['hold_displacement'],.25)
        stale=snapshots(1.01);self.assertFalse(judge.update(12,positions(target),target,stale)['complete'])
        self.assertEqual(judge.hold_seconds,0.)

    def test_fixed_checkpoints_or_a_missing_blocker_cannot_complete(self):
        judge=ContainmentJudge({'hold_seconds':3.,'minimum_target_displacement':.1})
        for t in range(8):result=judge.update(t,positions([0,0,.2]),[0,0,.2],snapshots())
        self.assertFalse(result['complete'])
        incomplete=snapshots();incomplete.pop('G3')
        result=judge.update(9,positions([0,0,.2]),[0,0,.2],incomplete)
        self.assertFalse(result['enclosed']);self.assertEqual(judge.hold_seconds,0.)

    def test_running_member_stops_when_required_peer_heartbeat_expires(self):
        actor=CooperativeActor('G1','ground',FLEET,{},Log());actor.started=True;actor.leader='U1';actor._adopt(proposal());actor.accepted=True;actor.phase='running';actor.commit_received=True
        actor.observations[actor.proposal['id']]={'id':'T1','position':[0,0,.2],'sim_time':10.}
        actor.readies={a:{'ready':True,'received_at':10. if a!='G3' else 7.} for a in MEMBERS.values()}
        command=actor.advance(10.,positions([0,0,.2])['G1'],None)
        self.assertEqual(command['skill'],'hold');self.assertEqual(command['reason'],'required_member_heartbeat_expired');self.assertGreater(actor.pause_count,0)

    def test_initial_model_observation_has_no_target_truth_or_peer_positions(self):
        actor=CooperativeActor('G1','ground',FLEET,{},Log())
        actor.advance(0,state('G1',[4,0,.25]),None)
        obs=actor.model_request(0)['observation']
        self.assertIsNone(obs.get('target'));self.assertNotIn('peer_positions',obs)

    def test_model_identity_and_protocol_phase_are_enforced(self):
        actor=CooperativeActor('G1','ground',FLEET,{},Log());actor.advance(0,state('G1',[4,0,.25]),None)
        with self.assertRaisesRegex(ValueError,'identity'):actor.apply_model_call('begin_search',{},receipt('G2'),0)
        with self.assertRaises(ValueError):actor.apply_model_call('commit_team',{'proposal_id':'invented'},receipt('G1'),0)
        actor.apply_model_call('begin_search',{},receipt('G1'),0)
        self.assertTrue(actor.started)

    def test_router_rejects_forged_sender_and_bounds_delivery(self):
        actors={a:CooperativeActor(a,k,FLEET,{},Log()) for a,k in FLEET.items()};log=Log()
        router=LocalRouter(FLEET,log,max_neighbors=2,radius=10.,delay=.05)
        states={a:state(a,[i*2,0,20 if a.startswith('U') else .25]) for i,a in enumerate(FLEET)}
        bad={'id':'x','source':'U1','kind':'CFP','body':{},'sent_at':0,'epoch':1,'ttl':4}
        with self.assertRaises(ValueError):router.publish('G1',[bad],states,0)
        router.publish('U1',[bad],states,0);router.deliver(actors,states,1)
        self.assertLessEqual(router.maximum_fanout,2)
        for t in (2,3,4):router.deliver(actors,states,t)
        before=len(log.rows);router.publish('U1',[bad],states,5);router.deliver(actors,states,6)
        self.assertEqual(len(log.rows),before)

    def test_an_unaccepted_or_inconsistent_contract_cannot_count_as_go(self):
        judge=ContainmentJudge({'hold_seconds':1})
        views=snapshots();views['G3']['phase']='preparing'
        self.assertFalse(judge.update(0,positions([0,0,.2]),[0,0,.2],views)['enclosed'])
        views=snapshots();views['G3']['proposal']['epoch']=2
        self.assertFalse(judge.update(1,positions([0,0,.2]),[0,0,.2],views)['enclosed'])
