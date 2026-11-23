import unittest
from unittest.mock import Mock
from closed_loop_v8.cooperation_models import CooperativeModel,tool_schema

FLEET={'U1':'aerial','U2':'aerial','G1':'ground','G2':'ground','G3':'ground','G4':'ground'}
class Log:
    def write(self,**row):pass
class TestCooperationModels(unittest.TestCase):
    def test_native_preflight_policy_is_explicitly_mock_and_not_fixed_actor_assignment(self):
        model=CooperativeModel('U1',FLEET,None,Log(),'mock')
        bids={'U2':{'costs':{'tracker':0}},'G2':{'costs':{'blocker_0':1,'blocker_1':9,'blocker_2':9}},'G3':{'costs':{'blocker_0':9,'blocker_1':1,'blocker_2':9}},'G4':{'costs':{'blocker_0':9,'blocker_1':9,'blocker_2':1}}}
        result=model.decide({'tool':'propose_team','observation':{'received_bids':bids}},0)
        self.assertEqual(result['args'],{'tracker':'U2','blocker_0':'G2','blocker_1':'G3','blocker_2':'G4'})
        self.assertEqual(result['receipt']['mode'],'mock')
    def test_tool_schema_separates_tracker_from_ground_roles(self):
        schema=tool_schema('propose_team',FLEET)['function']['parameters']['properties']
        self.assertEqual(set(schema['tracker']['enum']),{'U1','U2'});self.assertNotIn('U1',schema['blocker_0']['enum'])

    def test_model_repair_does_not_retain_invalid_tool_history(self):
        actor = CooperativeModel('U1', FLEET, None, Log(), 'mock')
        actor.mode = 'live'
        actor.client = Mock(last_receipt={'owner':'U1','mode':'live'})
        actor.client.turn.side_effect = [
            {'role':'assistant','content':'先选一个区域。'},
            {'role':'assistant','tool_calls':[{'id':'fresh','function':{'name':'begin_search','arguments':'{}'}}]},
        ]
        result = actor.decide({'tool':'begin_search','observation':{}}, 10)
        self.assertEqual(result['name'], 'begin_search')
        self.assertEqual(actor.last_call_id, 'fresh')
        self.assertEqual(len(actor.messages), 3)
        self.assertNotIn('先选一个区域。', str(actor.messages))

    def test_structured_repair_still_uses_a_live_model_response(self):
        actor = CooperativeModel('U1', FLEET, None, Log(), 'mock')
        actor.mode = 'live'
        actor.client = Mock(last_receipt={'owner':'U1','mode':'live','response_id':'repair'})
        actor.client.turn.return_value = {'role':'assistant','content':'准备搜索。'}
        actor.client.decide.return_value = {'action':'begin_search','args':{},'message':'同意开始'}
        result = actor.decide({'tool':'begin_search','observation':{}}, 10)
        self.assertEqual(result['receipt']['response_id'], 'repair')
        self.assertIsNone(actor.last_call_id)
        actor.client.decide.return_value = {'action':'offer_support','args':{}}
        with self.assertRaises(ValueError):
            actor.decide({'tool':'begin_search','observation':{}}, 10)
