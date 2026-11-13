"""One robot, one private conversation and a bounded skill-call loop."""
import copy
import json
import uuid
import math


def tool(name,description,properties,required):
    return {'type':'function','function':{'name':name,'description':description,
            'parameters':{'type':'object','properties':properties,'required':required,'additionalProperties':False}}}


TOOLS=[
    tool('navigate','Move your robot to an XY waypoint; aerial robots may include altitude.',
         {'target':{'type':'array','items':{'type':'number'},'minItems':2,'maxItems':3}},['target']),
    tool('verify','Ground robot physically verifies an observed object within one metre.',{'object_id':{'type':'string'}},['object_id']),
    tool('mark_safe','Ground robot marks an already verified nearby target safe; this is not physical transport.',{'object_id':{'type':'string'}},['object_id']),
    tool('stop','Stop movement and hold current position.',{},[]),
    tool('communicate','Share an observed target or coordination request with neighbors.',{'message':{'type':'string'}},['message']),
]


def validate_tool_call(call):
    """Validate the advertised model contract before adding internal RPC metadata."""
    if not isinstance(call,dict) or call.get('type')!='function' or not isinstance(call.get('id'),str) or not call['id'] or len(call['id'])>120:
        raise ValueError('invalid tool call')
    f=call.get('function',{});name=f.get('name')
    allowed={'navigate':{'target'},'verify':{'object_id'},'mark_safe':{'object_id'},'stop':set(),'communicate':{'message'}}
    if name not in allowed or not isinstance(f.get('arguments'),str):raise ValueError('unadvertised tool')
    args=json.loads(f['arguments'])
    if not isinstance(args,dict) or set(args)!=allowed[name]:raise ValueError('unexpected tool arguments')
    if name=='navigate':
        target=args['target']
        if not isinstance(target,list) or len(target) not in (2,3) or any(type(x) not in (int,float) or not math.isfinite(x) for x in target):
            raise ValueError('target must be a finite JSON numeric array')
    if name in ('verify','mark_safe') and (not isinstance(args['object_id'],str) or not args['object_id']):raise ValueError('invalid object id')
    if name=='communicate' and (not isinstance(args['message'],str) or not 0<len(args['message'])<=1000):raise ValueError('invalid message')
    return name,args


class RobotAgent:
    def __init__(self,agent_id,model=None,mode='live'):
        if mode not in ('live','mock','rule_fallback'):raise ValueError('unknown Agent mode')
        if mode!='rule_fallback' and model is None:raise ValueError('live/mock Agent requires a model')
        self.agent_id,self.model,self.mode=agent_id,model,mode
        self.messages=[{'role':'system','content':
            f'You control only robot {agent_id}. Work with neighbors using only local observations. '
            'Explore your sector, share detected targets, let the closest capable ground peer verify and mark safe. '
            'Never invent targets, claim actions completed, or command another robot. '
            'Use at most two provided tools per turn; navigate before operating. '
            'Obstacle or failed action requires replanning or stop. Give a brief action explanation. '
            'Task safe status means arrival/verification, not carrying a person.'}]
        self.memory={};self.rounds=0;self.last_explanation='';self.last_observation=None
        self._last_signature=None
        self.last_receipt=None

    def _signature(self,observation):
        state=observation['self']
        return json.dumps({'position':[round(x,1) for x in state['position']],
            'objects':observation.get('objects',[]),'messages':observation.get('messages',[]),
            'neighbors':[{'id':x['id'],'position':[round(v,0) for v in x['position']]} for x in observation.get('neighbors',[])],
            'last_result':observation.get('last_result'),'epoch':observation.get('epoch'),
            'tool_feedback':self.memory.get('last_result')},sort_keys=True)

    def needs_decision(self,observation):return self._signature(observation)!=self._last_signature

    def decide(self,observation):
        if observation['self']['id']!=self.agent_id:raise ValueError('observation identity mismatch')
        self._last_signature=self._signature(observation)
        self.last_observation=copy.deepcopy(observation);self.rounds+=1
        if self.mode=='rule_fallback':return self._rule(observation)
        if len(json.dumps(self.messages))>40000:
            self.messages=self.messages[:1]+[{'role':'user','content':'Your private action summary: '+json.dumps(self.memory)}]
        self.messages.append({'role':'user','content':json.dumps(observation,ensure_ascii=False)})
        response=self.model.turn(self.messages,TOOLS,tick=observation.get('frame'))
        self.last_receipt=copy.deepcopy(getattr(self.model,'last_receipt',None))
        self.messages.append(copy.deepcopy(response))
        self.last_explanation=(response.get('content') or 'tool decision')[:160]
        calls=response.get('tool_calls') or []
        if len(calls)>2:
            for call in calls:self.feedback(call['id'],{'status':'rejected','reason':'turn_budget_exceeded'})
            return []
        return copy.deepcopy(calls)

    def feedback(self,call_id,result):
        self.messages.append({'role':'tool','tool_call_id':call_id,'content':json.dumps(result,ensure_ascii=False)})
        self.memory['last_result']=copy.deepcopy(result)

    def _rule(self,o):
        """Explicit deterministic fallback, never labeled as a model decision."""
        if o.get('active_action'):return []
        for obj in o.get('objects',[]):self.memory[obj['id']]=copy.deepcopy(obj)
        for message in o.get('messages',[]):
            for obj in message.get('objects',[]):self.memory[obj['id']]=copy.deepcopy(obj)
        objects=[v for v in self.memory.values() if isinstance(v,dict) and 'position' in v and 'id' in v]
        kind=o['self']['kind'];pos=o['self']['position']
        target=next((x for x in objects if x.get('status')!='safe'),None)
        if target and kind=='ground':
            # Neighbor bids are public summaries, not private state reads.
            peers=[p for p in o.get('neighbors',[]) if p['kind']=='ground']+[o['self']]
            closest=min(peers,key=lambda p:((p['position'][0]-target['position'][0])**2+(p['position'][1]-target['position'][1])**2,p['id']))
            if closest['id']!=self.agent_id:return []
            distance=sum((pos[i]-target['position'][i])**2 for i in range(2))**.5
            if distance>.8:name,args='navigate',{'target':target['position'][:2]}
            else:name,args=('verify' if target.get('status')=='unverified' else 'mark_safe'),{'object_id':target['id']}
        elif not self.memory.get('sector_done'):
            sector=o['sector']
            distance=sum((pos[i]-sector[i])**2 for i in range(3 if kind=='aerial' and len(sector)==3 else 2))**.5
            if distance<.5:self.memory['sector_done']=True;return []
            name,args='navigate',{'target':sector}
        else:return []
        self.last_explanation=f'RULE FALLBACK: {name}'
        return [{'id':'rule-'+uuid.uuid4().hex,'type':'function','function':{'name':name,'arguments':json.dumps(args)}}]
