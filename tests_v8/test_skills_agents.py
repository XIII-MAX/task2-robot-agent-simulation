import importlib.util
import unittest


class Physics:
    def __init__(self):
        self.positions={'G1':[0.,0.,.27],'G2':[0.,1.,.27],'U1':[0.,0.,2.]};self.moves=[]
    def state(self,a):return {'id':a,'kind':'aerial' if a[0]=='U' else 'ground','position':list(self.positions[a]),'velocity':[0,0,0]}
    def move(self,a,t):self.moves.append((a,list(t)))
    def stop(self,a):pass


class TestSkills(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('closed_loop_v8.skills'),'action boundary absent')
        from closed_loop_v8.skills import SkillGateway
        self.physics=Physics();self.gateway=SkillGateway(self.physics,{'P1':[4,0,0]},bounds=[-10,10,-10,10])
    def action(self,**kw):
        data={'action_id':'a1','agent_id':'G1','epoch':1,'skill':'navigate','args':{'target':[3,0]}}
        data.update(kw);return data

    def test_navigation_is_asynchronous_and_idempotent(self):
        a=self.action();r=self.gateway.submit('G1',a)
        self.assertEqual(r['status'],'running');self.assertEqual(len(self.physics.moves),1)
        self.assertEqual(self.gateway.submit('G1',a)['status'],'running');self.assertEqual(len(self.physics.moves),1)
        self.gateway.update(.1);self.assertEqual(self.gateway.get('G1','a1')['status'],'running')
        self.physics.positions['G1']=[3,0,.27];self.gateway.update(.2)
        self.assertEqual(self.gateway.get('G1','a1')['status'],'succeeded')

    def test_wrong_robot_reused_id_and_nonfinite_target_rejected(self):
        self.assertEqual(self.gateway.submit('G2',self.action())['status'],'rejected')
        self.gateway.submit('G1',self.action())
        self.assertEqual(self.gateway.submit('G1',self.action(args={'target':[5,0]}))['status'],'rejected')
        self.assertEqual(self.gateway.submit('G1',self.action(action_id='bad',args={'target':[float('nan'),0]}))['status'],'rejected')

    def test_far_execution_and_aerial_operation_rejected(self):
        for a in (self.action(skill='verify',args={'object_id':'P1'}),
                  self.action(agent_id='U1',skill='mark_safe',args={'object_id':'P1'})):
            self.assertEqual(self.gateway.submit(a['agent_id'],a)['status'],'rejected')

    def test_cancel_and_stale_epoch_cannot_complete(self):
        self.gateway.submit('G1',self.action());self.gateway.cancel('G1','a1')
        self.physics.positions['G1']=[3,0,.27];self.gateway.update(2)
        self.assertEqual(self.gateway.get('G1','a1')['status'],'canceled')
        self.gateway.set_epoch('G1',2)
        self.assertEqual(self.gateway.submit('G1',self.action(action_id='old'))['status'],'rejected')

    def test_invalid_physics_pose_and_boolean_epoch_are_rejected(self):
        self.assertEqual(self.gateway.submit('G1',self.action(epoch=True))['status'],'rejected')
        self.physics.positions['G1']=[float('nan'),0,.27]
        self.assertEqual(self.gateway.submit('G1',self.action(skill='verify',args={'object_id':'P1'}))['status'],'rejected')

    def test_controller_failure_does_not_leave_busy_action(self):
        def broken_move(*args):raise RuntimeError('controller unavailable')
        self.physics.move=broken_move
        result=self.gateway.submit('G1',self.action())
        self.assertEqual(result['status'],'failed')
        self.assertNotEqual(self.gateway.get('G1','a1')['status'],'running')

    def test_stop_rejects_unknown_arguments_and_timeout_releases_operation(self):
        self.assertEqual(self.gateway.submit('G1',self.action(skill='stop',args={'target':[1,2]}))['status'],'rejected')
        self.physics.positions['G1']=[4,0,.27]
        self.gateway.submit('G1',self.action(skill='verify',args={'object_id':'P1'}))
        self.gateway.update(46)
        self.assertEqual(self.gateway.get('G1','a1')['status'],'timeout')
        self.assertFalse(self.gateway.leases)

    def test_non_json_numeric_targets_are_rejected(self):
        for target in ([True,0],['2',0]):
            self.assertEqual(self.gateway.submit('G1',self.action(args={'target':target}))['status'],'rejected')
        self.assertFalse(self.physics.moves)

    def test_nonfinite_telemetry_during_operation_cannot_succeed(self):
        self.physics.positions['G1']=[4,0,.27]
        self.gateway.submit('G1',self.action(skill='verify',args={'object_id':'P1'}))
        self.physics.positions['G1']=[float('nan'),0,.27];self.gateway.update(2)
        self.assertEqual(self.gateway.get('G1','a1')['status'],'failed')
        self.assertEqual(self.gateway.objects['P1']['status'],'unverified');self.assertFalse(self.gateway.leases)

    def test_stop_invalidates_pending_epoch_but_duplicate_stop_is_idempotent(self):
        stop=self.action(skill='stop',args={})
        self.assertEqual(self.gateway.submit('G1',stop)['status'],'succeeded')
        self.assertEqual(self.gateway.epochs['G1'],2)
        self.assertEqual(self.gateway.submit('G1',stop)['status'],'succeeded')
        self.assertEqual(self.gateway.epochs['G1'],2)
        self.assertEqual(self.gateway.submit('G1',self.action(action_id='late'))['reason'],'stale_epoch')

    def test_model_calls_match_advertised_schema_before_adaptation(self):
        from closed_loop_v8.agent import validate_tool_call
        invalid=[('scene_move',{'target':[1,0]}),('navigate',{'target':[1,0],'action_id':'injected'}),
                 ('navigate',{'target':[True,0]}),('navigate',{'target':['1',0]}),('stop',{'agent_id':'G2'})]
        for name,args in invalid:
            import json
            with self.assertRaises(ValueError):validate_tool_call({'id':'t','type':'function','function':{'name':name,'arguments':json.dumps(args)}})

    def test_verify_before_mark_safe_and_final_state(self):
        self.physics.positions['G1']=[4,0,.27]
        self.assertEqual(self.gateway.submit('G1',self.action(skill='mark_safe',args={'object_id':'P1'}))['status'],'rejected')
        self.gateway.submit('G1',self.action(action_id='v1',skill='verify',args={'object_id':'P1'}));self.gateway.update(2)
        self.assertEqual(self.gateway.objects['P1']['status'],'verified')
        self.gateway.submit('G1',self.action(action_id='s1',skill='mark_safe',args={'object_id':'P1'}));self.gateway.update(4)
        self.assertEqual(self.gateway.objects['P1']['status'],'safe')

    def test_agent_context_is_private_and_model_tools_round_trip(self):
        from closed_loop_v8.agent import RobotAgent
        class Model:
            def __init__(self):self.messages=[]
            def turn(self,messages,tools,**kw):
                self.messages.append(messages)
                return {'role':'assistant','content':'navigate to sector', 'tool_calls':[{'id':'c1','type':'function','function':{'name':'navigate','arguments':'{"target":[1,0]}'}}]}
        m1,m2=Model(),Model();g1=RobotAgent('G1',m1,'mock');g2=RobotAgent('G2',m2,'mock')
        o={'self':self.physics.state('G1'),'objects':[],'messages':[],'sector':[1,0]}
        decision=g1.decide(o)
        self.assertEqual(decision[0]['function']['name'],'navigate')
        g1.feedback('c1',{'status':'running','action_id':'a1'})
        self.assertEqual(g2.messages[0]['role'],'system');self.assertEqual(len(g2.messages),1)
        self.assertEqual(g1.messages[-1]['role'],'tool')
        self.assertEqual(g1.messages[-1]['tool_call_id'],'c1')

    def test_unchanged_observation_does_not_trigger_another_decision(self):
        from closed_loop_v8.agent import RobotAgent
        agent=RobotAgent('G1',mode='rule_fallback')
        observation={'self':self.physics.state('G1'),'objects':[],'messages':[],'sector':[1,0]}
        self.assertTrue(agent.needs_decision(observation));agent.decide(observation)
        self.assertFalse(agent.needs_decision(dict(observation,frame=100,sim_time=3.)))
        changed=dict(observation,objects=[{'id':'P1','position':[4,0,0],'status':'unverified'}])
        self.assertTrue(agent.needs_decision(changed))


if __name__=='__main__':unittest.main()
