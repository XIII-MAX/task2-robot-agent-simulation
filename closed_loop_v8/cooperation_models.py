"""Independent private LLM sessions for joint-task contract decisions."""
import copy,itertools,json,math,uuid
from .cooperation import ROLES
from .models import AgentModel

def tool_schema(name,fleet,observation=None):
    properties={};descriptions={'approach_report':'根据本机已收到的目标报告前往复核；此动作不等于实际看见或连续锁定目标','select_search_sector':'根据自身已搜索状态和收到的邻域租约选择可达未知搜索区，不得假定目标位置','begin_search':'接受搜索任务并开始自身搜索/待命控制','offer_support':'公布自身能力与自身路径成本，参加联合任务','propose_team':'根据收到的报价选择一个跟踪者和三个不同地面围控者','accept_team':'确认接受当前合同中属于自己的角色','commit_team':'在全部成员确认并物理就位后提交同一联合合同'}
    if name=='select_search_sector':properties={'sector_id':{'type':'string','enum':[s['id'] for s in (observation or {}).get('search_candidates',[])]}}
    elif name=='propose_team':
        properties={r:{'type':'string','enum':[a for a,k in fleet.items() if k==('aerial' if r=='tracker' else 'ground')]} for r in ROLES}
    elif name in ('accept_team','commit_team'):properties={'proposal_id':{'type':'string'}}
    return {'type':'function','function':{'name':name,'description':descriptions[name],'parameters':{'type':'object','properties':properties,'required':list(properties),'additionalProperties':False}}}

class CooperativeModel:
    def __init__(self,actor,fleet,profile,log,mode,*,history_turns=None):
        if mode not in ('live','mock'):raise ValueError('joint task requires explicit live or mock mode')
        self.actor=actor;self.fleet=fleet;self.mode=mode;self.log=log;self.client=AgentModel(actor,log,profile) if mode=='live' else None
        self.messages=[{'role':'system','content':f'你是机器人{actor}唯一的自主Agent。只依据提供的自身观测和收到的邻域消息决策，不可读取环境真值。选择本轮唯一提供的工具，不能用聊天代替动作。公开说明用简短中文，不输出私有推理。联合任务须由成员分别接受、物理就位并确认；跟踪失效必须暂停并换跟踪者。提出团队时按收到的真实可达成本选不同机器人，不选被隔离的跟踪者；禁止捏造未报价的成员。搜索目标位置未知，搜索阶段只能从给定search_candidates选择区域，优先低路径成本并避免收到的其他成员租约；真正到达才算访问。收到目标报告后，只有本机收到的报价使本机进入邻近候选时才提供approach_report，先前往复核，不能把报告等同实际锁定；未参与的无人机继续私有分区搜索。'}]
        self.last_call_id=None;self.last_explanation='';self.decisions=0
        self.history_turns=history_turns
    def decide(self,request,tick):
        self.decisions+=1;name=request['tool'];obs=request['observation']
        if self.mode=='mock':
            args={}
            if name=='select_search_sector':args={'sector_id':obs['search_candidates'][0]['id']}
            elif name=='propose_team':
                bids=obs['received_bids'];air=[a for a in bids if bids[a]['costs'].get('tracker') is not None]
                tracker=min(air,key=lambda a:bids[a]['costs']['tracker']);ground=[a for a in bids if self.fleet[a]=='ground']
                assignments=[]
                for members in itertools.permutations(ground,3):
                    costs=[bids[a]['costs'].get(r) for r,a in zip(ROLES[1:],members)]
                    if all(c is not None and math.isfinite(c) for c in costs):assignments.append((sum(costs),members))
                chosen=min(assignments)[1];args=dict(zip(ROLES,[tracker,*chosen]))
            elif name in ('accept_team','commit_team'):args={'proposal_id':obs['proposal']['id']}
            receipt={'owner':self.actor,'mode':'mock','response_id':'MOCK_ONLY-'+uuid.uuid4().hex}
            self.log.write(event='mock_cooperation_decision',agent_id=self.actor,sim_time=tick/30,name=name,args=args)
            return {'name':name,'args':args,'receipt':receipt,'explanation':'显式预检脚本决策，不是真实模型'}
        prompt = {'role':'user','content':json.dumps(obs,ensure_ascii=False)}
        tools = [tool_schema(name, self.fleet, obs)]
        request_history = [*self.messages, prompt]
        self.last_call_id = None
        explanation = None
        for attempt in range(2):
            response = self.client.turn(request_history, tools, tick=tick)
            calls = response.get('tool_calls') or []
            if len(calls) == 1 and calls[0]['function']['name'] == name:
                call = calls[0]
                args = json.loads(call['function'].get('arguments','{}'))
                self.last_call_id = call['id']
                explanation = response.get('content')
                self.messages.extend([prompt, copy.deepcopy(response)])
                break
            self.log.write(event='cooperation_model_reply_rejected', agent_id=self.actor,
                           sim_time=tick/30, expected_tool=name, tool_count=len(calls), attempt=attempt+1)
            request_history = [*self.messages, dict(prompt, content=prompt['content'] +
                               f'\n请用工具调用执行本轮唯一允许的 {name}，仅输出一个调用。')]
        else:
            # Some compatible model endpoints answer tool-only requests in prose.
            # Ask the same Agent for structured arguments and keep the ordinary skill gate.
            result = self.client.decide('device', f'根据给定观测，返回 JSON 对象，action 必须为 {name}，'
                                        'args 必须是动作的参数对象，message 为简短中文说明。',
                                        {'observation': obs, 'allowed_parameters': tools[0]['function']['parameters']}, tick=tick)
            if result.get('action') != name or not isinstance(result.get('args'), dict):
                raise ValueError('model did not return the allowed contract action')
            args = result['args']
            explanation = result.get('message')
        if not isinstance(args,dict):raise ValueError('contract tool arguments must be an object')
        if not isinstance(explanation, str):
            explanation = None
        self.last_explanation=(explanation or {'approach_report':'接受邻域报告，前往原生复核；连续实际观测后才报价跟踪','select_search_sector':'选择未访问且未被占用的可达区域进行搜索','begin_search':'接受任务，开始搜索','offer_support':'提交能力和可达成本','propose_team':'选择互补成员并提出角色合同','accept_team':'接受角色，按真实观测就位','commit_team':'全部就位，提交联合执行'}[name])[:160]
        return {'name':name,'args':args,'receipt':copy.deepcopy(self.client.last_receipt),'explanation':self.last_explanation}
    def feedback(self,result):
        if self.mode=='live' and self.last_call_id:
            self.messages.append({'role':'tool','tool_call_id':self.last_call_id,'content':json.dumps(result,ensure_ascii=False)})
            if self.history_turns is not None:
                # Each accepted exchange consists of an observation, a call, and its result.
                excess=len(self.messages)-1-self.history_turns*3
                if excess>0:
                    del self.messages[1:1+excess]
