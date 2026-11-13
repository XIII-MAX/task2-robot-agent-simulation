import json
from pathlib import Path
import tempfile
import unittest
from io import BytesIO
from unittest.mock import patch


class TestModelConfig(unittest.TestCase):
    def load(self, data, **kwargs):
        from closed_loop_v8.model_config import ModelConfig
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'models.json';p.write_text(json.dumps(data),encoding='utf-8')
            return ModelConfig.load(p, **kwargs)

    def config(self):
        return {'version':1,'default_profile':'primary','profiles':{
            'primary':{'provider':'generic','mode':'live','model':'chosen',
                       'base_url':'https://models.example/v1','api_key':'test-private-key',
                       'timeout':12,'attempts':1,'max_tokens':250}},'agents':{'U1':'secondary'}}

    def test_file_controls_default_and_per_agent_routing_without_env_overrides(self):
        data=self.config();data['profiles']['secondary']=dict(data['profiles']['primary'],model='other')
        with patch.dict('os.environ',{'ROBOT_LLM_MODEL':'unexpected'}):
            cfg=self.load(data);p=cfg.for_agent('G1','live')
        self.assertEqual(p.model,'chosen');self.assertEqual(p.timeout,12)
        self.assertEqual(p.endpoint,'https://models.example/v1/chat/completions')
        self.assertEqual(cfg.for_agent('U1','live').model,'other')
        self.assertNotIn('test-private-key',repr(p))

    def test_bad_references_unknown_fields_and_mode_fail_before_isaac(self):
        data=self.config()
        with self.assertRaises(ValueError):self.load(data)
        data['agents']={};data['profiles']['primary']['baseurl']='misspelling'
        with self.assertRaises(ValueError):self.load(data)
        del data['profiles']['primary']['baseurl']
        with self.assertRaises(ValueError):self.load(data).for_agent('G1','mock')

    def test_environment_key_reference_and_legacy_profiles(self):
        data=self.config();data['agents']={};p=data['profiles']['primary'];p.pop('api_key');p['api_key_env']='MY_MODEL_KEY'
        from closed_loop_v8.models import AgentModel
        with patch.dict('os.environ',{'MY_MODEL_KEY':'env-private'}):
            model=AgentModel('G1',None,self.load(data).for_agent('G1','live'))
        self.assertEqual(model._key,'env-private')
        legacy={'a':p,'agents':{'G1':'a'}}
        self.assertEqual(self.load(legacy).for_agent('G1','live').model,'chosen')

    def test_mock_never_uses_inline_production_key_and_budget_rejects_bool_nan(self):
        from closed_loop_v8.models import AgentModel,ModelProfile
        p=ModelProfile('generic','mock','fixture','http://127.0.0.1:9/v1',api_key='production-secret')
        self.assertEqual(AgentModel('G1',None,p)._key,'')
        for kwargs in ({'timeout':True},{'timeout':float('nan')},{'attempts':1.5},{'max_tokens':True}):
            with self.assertRaises(ValueError):ModelProfile('deepseek','live','chosen',**kwargs).validate()

    def test_file_profile_reaches_http_boundary_and_credentials_stay_out_of_logs(self):
        from closed_loop_v8.models import AgentModel
        from tests_v8.test_models import Log
        data=self.config();data['agents']={}
        log=Log();model=AgentModel('G1',log,self.load(data).for_agent('G1','live'))
        response={'id':'fixture','model':'chosen','choices':[{'finish_reason':'stop','message':{'role':'assistant','content':'ok'}}]}
        with patch('urllib.request.urlopen',return_value=BytesIO(json.dumps(response).encode())) as http:
            model.turn([{'role':'user','content':'check'}])
        request=http.call_args.args[0]
        self.assertEqual(request.full_url,'https://models.example/v1/chat/completions')
        self.assertEqual(json.loads(request.data)['model'],'chosen')
        self.assertEqual(request.get_header('Authorization'),'Bearer test-private-key')
        self.assertNotIn('test-private-key',json.dumps(log.events))


if __name__=='__main__':unittest.main()
