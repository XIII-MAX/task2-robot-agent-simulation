import importlib.util
import json
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from unittest.mock import patch


class Log:
    def __init__(self): self.events = []
    def write(self, **event): self.events.append(event)


class TestModels(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('closed_loop_v8'), 'v8 model integration is absent')
        from closed_loop_v8.models import AgentModel, ModelProfile
        self.AgentModel, self.Profile = AgentModel, ModelProfile

    def test_live_missing_key_fails_before_network(self):
        with patch.dict('os.environ', {}, clear=True):
            with self.assertRaisesRegex(ValueError, 'DEEPSEEK_API_KEY'):
                self.AgentModel('G1', Log(), self.Profile('deepseek', 'live', 'selected-model'))

    def test_mock_requires_explicit_mode_and_loopback(self):
        with self.assertRaises(ValueError):
            self.Profile('generic', 'mock', 'fixture', 'https://example.org/v1').validate()
        with self.assertRaises(ValueError):
            self.Profile('generic', 'live', 'fixture', 'http://127.0.0.1:18777/v1').validate()

    def test_kimi_omits_incompatible_temperature_and_preserves_tool_history(self):
        profile = self.Profile('kimi', 'live', 'selected-model')
        messages = [{'role':'assistant','content':None,'reasoning_content':'protocol-field',
                     'tool_calls':[{'id':'c1','type':'function','function':{'name':'stop','arguments':'{}'}}]},
                    {'role':'tool','tool_call_id':'c1','content':'{"status":"succeeded"}'}]
        body = profile.payload(messages, [{'type':'function','function':{'name':'stop'}}])
        self.assertNotIn('temperature', body)
        self.assertEqual(body['messages'][0]['reasoning_content'], 'protocol-field')
        self.assertEqual(body['messages'][1]['tool_call_id'], 'c1')

    def test_profile_env_and_endpoint_normalization(self):
        with patch.dict('os.environ', {'ROBOT_LLM_PROVIDER':'kimi','MOONSHOT_MODEL':'chosen',
                                      'MOONSHOT_BASE_URL':'https://api.moonshot.ai/v1/'}, clear=True):
            p = self.Profile.from_env()
        self.assertEqual(p.model, 'chosen')
        self.assertEqual(p.endpoint, 'https://api.moonshot.ai/v1/chat/completions')
        self.assertEqual(self.Profile('deepseek','live','m').endpoint,
                         'https://api.deepseek.com/chat/completions')

    def test_http_turn_and_json_decision_have_receipts_without_credentials(self):
        bodies = []
        headers = []
        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                bodies.append(json.loads(self.rfile.read(int(self.headers['Content-Length']))))
                headers.append(self.headers['Authorization'])
                result={'id':'receipt-1','model':'fixture-response','usage':{'total_tokens':7},
                        'choices':[{'finish_reason':'stop','message':{'role':'assistant','content':'{"accept":true}'}}]}
                data=json.dumps(result).encode(); self.send_response(200); self.end_headers(); self.wfile.write(data)
            def log_message(self,*args): pass
        server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
        thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
        try:
            log=Log(); profile=self.Profile('generic','mock','fixture',f'http://127.0.0.1:{server.server_port}/v1')
            with patch.dict('os.environ', {'ROBOT_LLM_API_KEY':'do-not-log-this'}):
                model=self.AgentModel('G1',log,profile)
                self.assertEqual(model.decide('device','accept?',{'x':1},3),{'accept':True})
            self.assertEqual(bodies[0]['messages'][-1]['role'],'user')
            self.assertEqual(model.successes,1)
            receipt=next(e for e in log.events if e['event']=='model_response')
            self.assertEqual(receipt['response_id'],'receipt-1')
            self.assertEqual(log.events[-1]['mode'],'mock')
            self.assertNotIn('do-not-log-this',json.dumps(log.events))
            self.assertEqual(headers,['Bearer explicit-mock'])
        finally:
            server.shutdown();server.server_close();thread.join()

    def test_invalid_json_not_accepted(self):
        for text in ('[]','{"accept":true} trailing','not json'):
            with self.assertRaises(ValueError): self.AgentModel.content_json(text)
        self.assertEqual(self.AgentModel.content_json('```json\n{"accept":false}\n```'),{'accept':False})

    def test_truncated_response_has_safe_diagnostic_and_no_action_receipt(self):
        log=Log();model=self.AgentModel('G1',log,self.Profile('generic','mock','fixture','http://127.0.0.1:1',attempts=1))
        result={'choices':[{'finish_reason':'length','message':{'role':'assistant','content':'sensitive-provider-body'}}]}
        with patch('urllib.request.urlopen') as request:
            request.return_value.__enter__.return_value.read.return_value=json.dumps(result).encode()
            with self.assertRaisesRegex(RuntimeError,'response_truncated'):model.turn([{'role':'user','content':'test'}])
        self.assertEqual(log.events[0]['error_reason'],'response_truncated');self.assertIsNone(model.last_receipt)
        self.assertNotIn('sensitive-provider-body',json.dumps(log.events))


if __name__ == '__main__': unittest.main()
