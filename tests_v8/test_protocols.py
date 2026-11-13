import importlib.util
import unittest
from test_skills_agents import Physics


class TestProtocols(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('closed_loop_v8.isaac_environment'),'protocol adapter absent')
        from closed_loop_v8.isaac_environment import IsaacEnvironment
        from closed_loop_v8.skills import SkillGateway
        self.physics=Physics();self.g=SkillGateway(self.physics,{'P1':[4,0,0]})
        self.e=IsaacEnvironment(self.g,{'ground':1.5,'aerial':3.})

    def test_mcp_discovery_and_action_status_use_actual_gateway(self):
        tools=self.e.rpc('G1','tools/list',{})
        self.assertIn('scene_move',[x['name'] for x in tools['tools']])
        r=self.e.rpc('G1','tools/call',{'name':'scene_move','arguments':{'agent_id':'G1','target':[2,0],'action_id':'rpc1'}})
        self.assertEqual(r['structuredContent']['status'],'running')
        self.assertEqual(len(self.physics.moves),1)
        self.physics.positions['G1']=[2,0,.27];self.g.update(1)
        r=self.e.rpc('G1','tools/call',{'name':'scene_action_status','arguments':{'agent_id':'G1','action_id':'rpc1'}})
        self.assertEqual(r['structuredContent']['status'],'succeeded')

    def test_local_sense_has_no_hidden_objects_or_other_private_state(self):
        result=self.e.sense('G1')
        self.assertEqual(result['objects'],[])
        self.assertNotIn('actions',result)

    def test_protocol_calls_cannot_control_another_robot(self):
        r=self.e.rpc('G1','tools/call',{'name':'scene_move','arguments':{'agent_id':'G2','target':[2,0]}})
        self.assertTrue(r['isError']);self.assertEqual(len(self.physics.moves),0)

    def test_delayed_model_epoch_is_not_retagged_as_current(self):
        self.g.set_epoch('G1',2)
        result=self.e.rpc('G1','tools/call',{'name':'navigate','arguments':{'target':[2,0],'epoch':1}})
        self.assertEqual(result['structuredContent']['reason'],'stale_epoch')
        self.assertEqual(self.physics.moves,[])

    def test_a2a_rejects_non_neighbor_and_deduplicates(self):
        message={'messageId':'m1','source':'G1','destination':'G2','parts':[{'data':{'message':'target reported'}}]}
        self.assertTrue(self.e.send_message('G1',message)['received'])
        self.assertTrue(self.e.send_message('G1',message)['duplicate'])
        self.assertEqual(len(self.e.inboxes['G2']),1)
        self.physics.positions['G2']=[100,0,.27]
        with self.assertRaises(ValueError):self.e.send_message('G1',dict(message,messageId='m2'))

    def test_external_message_is_visible_to_receiver_and_cleared_only_after_delivery(self):
        message={'messageId':'m1','source':'G1','destination':'G2','parts':[{'data':{'message':'help'}}]}
        self.e.send_message('G1',message)
        self.assertEqual(self.e.sense('G2')['messages'][0]['messageId'],'m1')
        self.e.acknowledge('G2',['m1']);self.assertEqual(self.e.sense('G2')['messages'],[])

    def test_communication_call_is_idempotent_and_stale_call_has_no_effect(self):
        first=self.e.broadcast('G1',{'message':'help'},'call1',epoch=1)
        second=self.e.broadcast('G1',{'message':'help'},'call1',epoch=1)
        self.assertEqual(first['status'],'succeeded');self.assertTrue(second['duplicate'])
        self.assertEqual(len(self.e.inboxes['G2']),1)
        collision=self.e.broadcast('G1',{'message':'changed'},'call1',epoch=1)
        self.assertEqual(collision['status'],'rejected')
        self.g.set_epoch('G1',2)
        self.assertEqual(self.e.broadcast('G1',{'message':'late'},'call2',epoch=1)['reason'],'stale_epoch')


if __name__=='__main__':unittest.main()
