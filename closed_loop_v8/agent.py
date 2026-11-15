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
    tool('verify','Ground robot verifies a reported object inside the configured inspection radius; incident verification requires a sensor evidence sample.',{'object_id':{'type':'string'}},['object_id']),
    tool('assign_response','After observing an incident, select exactly one currently reachable ground responder from candidate_responders.',
         {'object_id':{'type':'string'},'responder':{'type':'string'}},['object_id','responder']),
    tool('isolate','Ground responder marks a verified incident isolated and awaiting manual maintenance; does not remove or repair it.',{'object_id':{'type':'string'}},['object_id']),
    tool('mark_safe','Ground robot marks an already verified nearby target safe; this is not physical transport.',{'object_id':{'type':'string'}},['object_id']),
    tool('stop','Stop movement and hold current position.',{},[]),
    tool('communicate','Share an observed target or coordination request with neighbors.',{'message':{'type':'string'}},['message']),
]


def tools_for_kind(kind,incident=False):
    tools=copy.deepcopy([t for t in TOOLS if incident or t['function']['name'] not in ('assign_response','isolate')])
    for item in tools:
        if item['function']['name']=='navigate':
            schema=item['function']['parameters']['properties']['target'];length=2 if kind=='ground' else 3
            schema.update(minItems=length,maxItems=length)
    return tools


def validate_tool_call(call):
    """Validate the advertised model contract before adding internal RPC metadata."""
    if not isinstance(call,dict) or call.get('type')!='function' or not isinstance(call.get('id'),str) or not call['id'] or len(call['id'])>120:
        raise ValueError('invalid tool call')
    f=call.get('function',{});name=f.get('name')
    allowed={'navigate':{'target'},'verify':{'object_id'},'mark_safe':{'object_id'},'assign_response':{'object_id','responder'},'isolate':{'object_id'},'stop':set(),'communicate':{'message'}}
    if name not in allowed or not isinstance(f.get('arguments'),str):raise ValueError('unadvertised tool')
    args=json.loads(f['arguments'])
    if not isinstance(args,dict) or set(args)!=allowed[name]:raise ValueError('unexpected tool arguments')
    if name=='navigate':
        target=args['target']
        if not isinstance(target,list) or len(target) not in (2,3) or any(type(x) not in (int,float) or not math.isfinite(x) for x in target):
            raise ValueError('target must be a finite JSON numeric array')
    if name in ('verify','mark_safe','isolate','assign_response') and (not isinstance(args['object_id'],str) or not args['object_id']):raise ValueError('invalid object id')
    if name=='assign_response' and (not isinstance(args['responder'],str) or not args['responder'].startswith('G')):raise ValueError('invalid responder')
    if name=='communicate' and (not isinstance(args['message'],str) or not 0<len(args['message'])<=1000):raise ValueError('invalid message')
    return name,args


class RobotAgent:
    def __init__(self,agent_id,model=None,mode='live',incident_mode=False):
        if mode not in ('live','mock','rule_fallback'):raise ValueError('unknown Agent mode')
        if mode!='rule_fallback' and model is None:raise ValueError('live/mock Agent requires a model')
        self.agent_id,self.model,self.mode=agent_id,model,mode
        self.incident_mode=incident_mode
        self.messages=[{'role':'system','content':
            f'You control only robot {agent_id}. Work with neighbors using only local observations. '
            'Explore your sector, share detected targets, let the closest capable ground peer verify and mark safe. '
            'Never invent targets, claim actions completed, or command another robot. '
            'Use at most two provided tools per turn; navigate before operating. '
            'Obstacle or failed action requires replanning or stop. Give a brief action explanation. '
            'The task field contains your actual received mission and assignment; follow it within your capabilities. '
            'Write the public action explanation in concise Chinese, at most40 characters; do not expose private reasoning. '
            'Ground navigate takes exactly [x,y]; aerial navigate takes [x,y,world_z]. World Z may be negative. '
            'Prefer reachable_waypoints exactly as provided; do not invent offset exploration coordinates. '
            'Complete every assigned patrol waypoint in order; patrol.next_waypoint is the current assignment. '
            'Respect assigned_actor on targets. If assigned to a peer, share the finding and continue your patrol. '
            'When patrol is complete, hold unless a nearby target is assigned to you. '
            'Announce your patrol intent once to nearby peers with communicate when neighbors exist. '
            'Call stop alone when holding; do not keep issuing stop if the scene is unchanged. '
            'Task safe status means arrival/verification, not carrying a person.'}]
        if incident_mode:self.messages[0]['content']+=(
            ' Only a direct camera_frustum_physx_semantic incident with candidate_responders permits assign_response: select one reachable ground robot by path length/capability, then resume patrol. '
            'An unassigned a2a_report is not your own detection: continue patrol while awaiting dispatch; do not self-assign from that report. '
            'For an incident assigned to you, interrupt patrol: navigate to its exact approach_position, verify to capture evidence, then isolate; after containment resume unfinished patrol. '
            'Never claim repair/removal: isolation is a virtual mark awaiting manual maintenance. Reports are not your own visual detections.')
        self.memory={};self.rounds=0;self.last_explanation='';self.last_observation=None
        self._last_signature=None
        self.last_receipt=None
        self._idle_scene=None

    def _signature(self,observation):
        state=observation['self']
        return json.dumps({'position':[round(x,1) for x in state['position']],
            'objects':observation.get('objects',[]),'messages':observation.get('messages',[]),
            'neighbors':[{'id':x['id'],'position':[round(v,0) for v in x['position']]} for x in observation.get('neighbors',[])],
            'last_result':observation.get('last_result'),'epoch':observation.get('epoch'),
            'tool_feedback':self.memory.get('last_result'),'patrol':observation.get('patrol')},sort_keys=True)

    def _scene_signature(self,observation):
        data=json.loads(self._signature(observation))
        for key in ('epoch','last_result','tool_feedback'):data.pop(key,None)
        return json.dumps(data,sort_keys=True)

    def needs_decision(self,observation):
        if observation.get('patrol',{}).get('complete') and not observation.get('messages'):
            if not any(o.get('status') not in ('safe','contained') and o.get('assigned_actor',self.agent_id)==self.agent_id for o in observation.get('objects',[])):
                return False
        if self._idle_scene==self._scene_signature(observation):return False
        return self._signature(observation)!=self._last_signature

    def decide(self,observation):
        if observation['self']['id']!=self.agent_id:raise ValueError('observation identity mismatch')
        self._last_signature=self._signature(observation)
        self._idle_scene=None
        self.last_observation=copy.deepcopy(observation);self.rounds+=1
        if self.mode=='rule_fallback':return self._rule(observation)
        if len(json.dumps(self.messages))>40000:
            self.messages=self.messages[:1]+[{'role':'user','content':'Your private action summary: '+json.dumps(self.memory)}]
        self.messages.append({'role':'user','content':json.dumps(observation,ensure_ascii=False)})
        response=self.model.turn(self.messages,tools_for_kind(observation['self']['kind'],incident=self.incident_mode),tick=observation.get('frame'))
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
        if result.get('skill')=='stop' and result.get('status')=='succeeded' and self.last_observation:
            self._idle_scene=self._scene_signature(self.last_observation)

    def _rule(self,o):
        """Explicit deterministic fallback, never labeled as a model decision."""
        if o.get('active_action'):return []
        for obj in o.get('objects',[]):self.memory[obj['id']]=copy.deepcopy(obj)
        for message in o.get('messages',[]):
            for obj in message.get('objects',[]):self.memory[obj['id']]=copy.deepcopy(obj)
        objects=[v for v in self.memory.values() if isinstance(v,dict) and 'position' in v and 'id' in v]
        kind=o['self']['kind'];pos=o['self']['position']
        target=next((x for x in objects if x.get('status')!='safe' and x.get('assigned_actor',self.agent_id)==self.agent_id),None)
        if target and kind=='ground':
            # Neighbor bids are public summaries, not private state reads.
            peers=[p for p in o.get('neighbors',[]) if p['kind']=='ground']+[o['self']]
            closest=min(peers,key=lambda p:((p['position'][0]-target['position'][0])**2+(p['position'][1]-target['position'][1])**2,p['id']))
            if closest['id']!=self.agent_id:return []
            distance=sum((pos[i]-target['position'][i])**2 for i in range(2))**.5
            if distance>.8:name,args='navigate',{'target':target['position'][:2]}
            else:name,args=('verify' if target.get('status')=='unverified' else 'mark_safe'),{'object_id':target['id']}
        elif not o.get('patrol',{}).get('complete') and (o.get('patrol') or not self.memory.get('sector_done')):
            sector=o['sector']
            distance=sum((pos[i]-sector[i])**2 for i in range(3 if kind=='aerial' and len(sector)==3 else 2))**.5
            if distance<(.2 if o.get('patrol') else .5):self.memory['sector_done']=True;return []
            name,args='navigate',{'target':sector}
        else:return []
        self.last_explanation=f'RULE FALLBACK: {name}'
        return [{'id':'rule-'+uuid.uuid4().hex,'type':'function','function':{'name':name,'arguments':json.dumps(args)}}]
