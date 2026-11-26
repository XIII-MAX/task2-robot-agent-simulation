"""Private logical robot actors, bounded message transport and a read-only judge.

The transport/judge never selects a team or assigns another robot's action.
"""
import copy
import heapq
import math
import uuid
import numpy as np

ROLES=('tracker','blocker_0','blocker_1','blocker_2')


def formation_goal(target,role,radius=1.8):
    index=int(role.rsplit('_',1)[-1]);angle=index*2*math.pi/3
    return [float(target[0]+radius*math.cos(angle)),float(target[1]+radius*math.sin(angle))]


class LocalRouter:
    def __init__(self,fleet,log,max_neighbors=4,radius=12.,delay=.05):
        self.fleet=fleet;self.log=log;self.max_neighbors=max_neighbors;self.radius=radius;self.delay=delay
        self.queue=[];self.sequence=0;self.published=set();self.seen=set();self.scheduled=set();self.maximum_fanout=0
        self.drop_observations_from={};self.deliveries=0;self.drops=0;self.public_messages=[];self._public_contracts={};self._public_telemetry={}

    def _schedule(self,relay,message,states,now,ttl):
        if ttl<0:return
        peers=sorted((math.dist(states[relay]['position'][:2],s['position'][:2]),a) for a,s in states.items() if a!=relay)
        # Suppress already queued copies before selecting bounded fanout.
        # Otherwise dense clusters repeatedly spend all slots on duplicates
        # and never forward through an available distant intermediate node.
        available=[a for distance,a in peers if distance<=self.radius and (message['source'],message['id'],a) not in self.scheduled]
        # Model-accepted contract recipients have routing priority; relay
        # still respects the same local radius and bounded outgoing fanout.
        body=message.get('body',{})
        audience=([body['recipient']] if body.get('patrol_pair') and body.get('recipient')
                  else body.get('members',[]) if message['kind']=='OBS' else [])
        preferred=[a for a in available if a in audience]
        # Preserve one local link of each capability, including the relay's
        # own kind, so dense scout clusters retain a ground forwarding chain.
        for kind in dict.fromkeys(self.fleet[a] for a in available):
            candidate=next(a for a in available if self.fleet[a]==kind)
            if candidate not in preferred:preferred.append(candidate)
        peers=(preferred+[a for a in available if a not in preferred])[:self.max_neighbors]
        self.maximum_fanout=max(self.maximum_fanout,len(peers))
        for peer in peers:
            if len(self.queue)>=4096:
                self.drops+=1;continue
            self.scheduled.add((message['source'],message['id'],peer))
            self.sequence+=1;heapq.heappush(self.queue,(now+self.delay,self.sequence,peer,relay,ttl,copy.deepcopy(message)))

    def publish(self,source,messages,states,now):
        for message in messages:
            if message.get('source')!=source or source not in self.fleet:raise ValueError('message identity denied')
            key=(source,message['id'])
            if key in self.published:continue
            self.published.add(key);self.seen.add((source,message['id'],source));self.scheduled.add((source,message['id'],source))
            if message['kind']=='OBS' and self.drop_observations_from.get(source,-1)>now:
                self.drops+=1;self.log.write(event='cooperation_packet_dropped',sim_time=now,agent_id=source,kind='OBS',reason='explicit_simulated_observation_link_fault');continue
            self._schedule(source,message,states,now,message.get('ttl',5))

    def deliver(self,actors,states,now):
        while self.queue and self.queue[0][0]<=now:
            _,_,destination,relay,ttl,message=heapq.heappop(self.queue);key=(message['source'],message['id'],destination)
            if key in self.seen:continue
            self.seen.add(key);self.deliveries+=1;actors[destination].receive(message,now)
            text=message['kind']+' · '+message.get('body',{}).get('summary','联合任务消息')
            row={'id':message['id'],'source':message['source'],'destination':destination,'sim_time':now,'text':text}
            public_key=(message['kind'],message['source'],message.get('body',{}).get('proposal_id') or message.get('body',{}).get('proposal',{}).get('id'))
            pair=message.get('body',{}).get('patrol_pair')
            if pair:
                if destination==message['body'].get('recipient'):
                    row['patrol_pair']=pair
                    self._public_contracts[(message['kind'],message['source'],pair)]=row
            elif message['kind'] in ('PROPOSE','ACK','COMMIT','COMMIT_ACK','ABORT'):
                self._public_contracts.setdefault(public_key,row)
                if len(self._public_contracts)>40:self._public_contracts.pop(next(iter(self._public_contracts)))
            else:
                self._public_telemetry[public_key]=row
                if len(self._public_telemetry)>16:self._public_telemetry.pop(next(iter(self._public_telemetry)))
            self.public_messages=sorted([*self._public_contracts.values(),*self._public_telemetry.values()],key=lambda r:r['sim_time'])
            self.log.write(event='a2a_neighbor_message',messageId=message['id'],source=message['source'],destination=destination,
                           relay=relay,sim_time=now,channel='bounded_simulated_neighbor_xy',kind=message['kind'],parts=[{'data':{'message':text}}])
            self._schedule(destination,message,states,now,ttl-1)


class CooperativeActor:
    def __init__(self,actor_id,kind,fleet,settings,log):
        self.id=actor_id;self.kind=kind;self.fleet=dict(fleet);self.cfg=settings;self.log=log
        self.started=False;self.volunteered=False;self.phase='awaiting_model';self.leader=None;self.epoch=0
        self.proposal=None;self.accepted=False;self.commit_received=False;self.commit_acks={};self.acks={};self.readies={}
        self.bids={};self.quarantine={};self.known_target=None;self.own_seen=None;self.observations={}
        self.outbox=[];self.seen=set();self.receipts=[];self.start_receipt=None;self.accept_receipt=None
        self.own=None;self.initial=None;self.now=0.;self.last_emit={};self.last_reason='';self.go_count=0;self.pause_count=0
        self.last_explanation='';self._cooldown=0.;self.last_model_action=None;self.lock_since=None;self.lock_announced=False
        self.report_received_at=None;self.response_receipt=None;self._response_candidates_cache=[]
        self.lane_evidence=None
        self.search=None
        if settings.get('exploration'):
            from .exploration import SearchState
            search_cfg=dict(settings['exploration']);search_cfg['distance_fn']=settings.get('distance_fn')
            def search_emit(kind,body):
                self.emit(kind,body);self.event('search_sector_visited' if kind=='SEARCH_REPORT' else 'search_sector_claimed',body=copy.deepcopy(body))
            self.search=SearchState(actor_id,kind,fleet,search_cfg,search_emit)

    def event(self,event_name,**extra):self.log.write(event=event_name,agent_id=self.id,sim_time=self.now,**extra)
    def emit(self,kind,body,epoch=None):
        body=copy.deepcopy(body);message={'id':self.id+'-'+uuid.uuid4().hex,'source':self.id,'kind':kind,'body':body,'sent_at':self.now,'epoch':self.epoch if epoch is None else epoch,'ttl':5}
        self.outbox.append(message)
    def drain_outbox(self):result=self.outbox;self.outbox=[];return result
    def due(self,name,period):
        if self.now-self.last_emit.get(name,-1e9)<period:return False
        self.last_emit[name]=self.now;return True
    def role(self):return next((r for r,a in (self.proposal or {}).get('members',{}).items() if a==self.id),None)
    def _valid_members(self,members):
        return isinstance(members,dict) and set(members)==set(ROLES) and len(set(members.values()))==4 and all(a in self.fleet and self.fleet[a]==('aerial' if r=='tracker' else 'ground') for r,a in members.items())
    def _adopt(self,proposal):
        self.proposal=copy.deepcopy(proposal);self.epoch=proposal['epoch'];self.accepted=False;self.commit_received=False
        self.acks={};self.readies={};self.commit_acks={};self.accept_receipt=None
        self.phase='awaiting_acceptance' if self.role() else 'coordinating' if self.leader==self.id else 'supporting'
        self.event('cooperation_proposal_seen',proposal=copy.deepcopy(proposal))
    def _abort(self,reason,announce=True):
        if not self.proposal:return
        old=self.proposal;tracker=old['members']['tracker'];self.quarantine[tracker]=self.now+30.
        if announce:self.emit('ABORT',{'proposal_id':old['id'],'tracker':tracker,'reason':reason,'summary':'跟踪失效，联合暂停并重新组队'})
        self.event('cooperation_paused',reason=reason,proposal_id=old['id'],tracker=tracker)
        self.phase='paused';self.last_reason=reason;self.pause_count+=1;self.proposal=None;self.accepted=False;self.commit_received=False;self._cooldown=self.now+.5

    def receive(self,message,now):
        self.now=now
        if message.get('source') not in self.fleet or now-message.get('sent_at',-1e9)>10 or message.get('ttl',-1)<0:return
        key=(message['source'],message['id'])
        if key in self.seen:return
        self.seen.add(key);source=message['source'];kind=message['kind'];body=message.get('body',{})
        if self.search:self.search.receive(message,now)
        if kind=='LANE_EVIDENCE':
            pair=self.search.pair if self.search else None
            if (pair and pair['ground']==self.id and pair['air']==source
                    and body.get('recipient')==self.id and body.get('patrol_pair')==pair['id']):
                self.lane_evidence=dict(copy.deepcopy(body),received_at=now,message_id=message['id'])
                self.event('lane_candidate_received',source=source,message_id=message['id'],evidence=self.lane_evidence)
        elif kind in ('CFP','SIGHTING'):
            target=body.get('target')
            if target and self.report_received_at is None:self.report_received_at=now
            if target and (self.known_target is None or target['sim_time']>self.known_target['sim_time']):self.known_target=copy.deepcopy(target)
            if kind=='CFP':self.leader=min(filter(None,(self.leader,source)));self.epoch=max(1,self.epoch)
        elif kind=='BID':self.bids[source]=dict(copy.deepcopy(body),received_at=now)
        elif kind=='PROPOSE':
            p=body.get('proposal',{})
            if source!=self.leader or not self._valid_members(p.get('members')) or p.get('leader')!=source:return
            if p.get('epoch',0)<=self.epoch and (not self.proposal or p.get('id')!=self.proposal['id']):return
            if self.quarantine.get(p['members']['tracker'],-1)>now:return
            if not self.proposal or p['id']!=self.proposal['id']:self._adopt(p)
        elif kind=='OBS':
            target=body.get('target');p=self.proposal
            if p and source==p['members']['tracker'] and body.get('proposal_id')==p['id'] and target:
                old=self.observations.get(p['id'])
                if old is None or target['sim_time']>old['sim_time']:self.observations[p['id']]=copy.deepcopy(target)
        elif self.proposal and body.get('proposal_id')==self.proposal['id']:
            p=self.proposal
            if kind in ('ACK','READY','COMMIT_ACK') and source in p['members'].values():
                target={'ACK':self.acks,'READY':self.readies,'COMMIT_ACK':self.commit_acks}[kind];target[source]=dict(copy.deepcopy(body),received_at=now)
            elif kind=='COMMIT' and source==self.leader:self.commit_received=True
            elif kind=='ABORT':self._abort(body.get('reason','peer_abort'),announce=False)

    def current_target(self):
        if not self.proposal:return None
        target=self.observations.get(self.proposal['id'])
        return target if target and self.now-target['sim_time']<=self.cfg.get('max_target_age',1.) else None
    def _costs(self):
        if not self.known_target or not self.own:return {}
        target=self.known_target['position'];result={}
        if self.kind=='aerial':
            visible=bool(self.own_seen and self.now-self.own_seen['sim_time']<=.5 and self.lock_since is not None and self.now-self.lock_since>=self.cfg.get('minimum_lock_seconds',0.))
            result['tracker']=math.dist(self.own['position'][:2],target[:2]) if visible else None
        else:
            for role in ROLES[1:]:
                goal=formation_goal(target,role,self.cfg.get('radius',1.8))
                try:
                    fn=self.cfg.get('distance_fn');result[role]=float(fn(self.own['position'][:2],goal) if fn else math.dist(self.own['position'][:2],goal))
                except ValueError:result[role]=None
        return result
    def eligible_bids(self):
        return {a:copy.deepcopy(b) for a,b in self.bids.items() if self.now-b['received_at']<=8 and (self.fleet[a]!='aerial' or self.quarantine.get(a,-1)<=self.now) and any(v is not None for v in b.get('costs',{}).values())}
    def clear_core_mode(self):return bool(self.search and self.cfg.get('exploration',{}).get('continue_unselected_aerial_search'))
    def response_candidates(self):
        if not self.clear_core_mode() or not self.known_target:return []
        costs={}
        for a,bid in self.bids.items():
            value=bid.get('approach_distance')
            if self.fleet[a]=='aerial' and self.now-bid['received_at']<=8 and self.quarantine.get(a,-1)<=self.now and isinstance(value,(int,float)) and math.isfinite(value) and value>=0:costs[a]=value
        if self.kind=='aerial' and self.own and self.quarantine.get(self.id,-1)<=self.now:costs[self.id]=math.dist(self.own['position'][:2],self.known_target['position'][:2])
        expected={a for a,k in self.fleet.items() if k=='aerial' and self.quarantine.get(a,-1)<=self.now}
        # An incomplete or expired neighborhood is not evidence that self is
        # the nearest remaining scout. Retain the last complete private view;
        # on first contact, keep searching until all eligible bids are fresh.
        if expected<=set(costs):self._response_candidates_cache=sorted(costs,key=lambda a:(costs[a],a))[:self.cfg['exploration'].get('response_candidate_count',2)]
        return [a for a in self._response_candidates_cache if a in expected]
    def continue_search(self):
        if not self.known_target:return True
        if self.search and self.kind=='ground' and self.cfg['exploration'].get('continue_unselected_ground_search'):
            return not self.role() and self.id!=self.leader
        if not self.clear_core_mode() or self.kind!='aerial' or self.role() or self.id==self.leader:return False
        if self.report_received_at is None or self.now-self.report_received_at<self.cfg['exploration'].get('response_bid_grace_seconds',2.):return False
        return self.id not in self.response_candidates()
    def all_ready(self):
        return bool(self.proposal) and all(a in self.acks and a in self.readies and self.readies[a].get('ready') and self.now-self.readies[a]['received_at']<=2 for a in self.proposal['members'].values())
    def model_request(self,now):
        self.now=now;tool=None;search_candidates=None
        if not self.started:tool='begin_search'
        elif self.leader and not self.volunteered:tool='offer_support'
        elif self.proposal and self.role() and not self.accepted:tool='accept_team'
        elif self.clear_core_mode() and self.kind=='aerial' and self.known_target and not self.role() and self.response_receipt is None and self.report_received_at is not None and now-self.report_received_at>=self.cfg['exploration'].get('response_bid_grace_seconds',2.) and self.id in self.response_candidates():tool='approach_report'
        elif self.search and self.continue_search() and self.search.goal is None and (search_candidates:=self.search.candidates(now)):tool='select_search_sector'
        elif self.id==self.leader and not self.proposal and now>=self._cooldown:
            bids=self.eligible_bids();ground=[a for a in bids if self.fleet[a]=='ground'];air=[a for a in bids if self.fleet[a]=='aerial']
            if len(ground)>=3 and air and now-self.last_emit.get('first_bid',now)>=1.:tool='propose_team'
        elif self.id==self.leader and self.proposal and not self.commit_received and self.all_ready():tool='commit_team'
        if not tool:return None
        obs={'self':copy.deepcopy(self.own),'task':'搜索移动目标，持续空中跟踪，三地面联合动态围控；失去数据先暂停并重新确认',
             'phase':self.phase,'allowed_tool':tool,'leader':self.leader,'epoch':self.epoch,
             'target':copy.deepcopy(self.known_target),'my_costs':self._costs(),'received_bids':self.eligible_bids(),
             'proposal':copy.deepcopy(self.proposal),'ready_members':copy.deepcopy(self.readies),'last_pause_reason':self.last_reason,
             'quarantined_trackers':sorted(a for a,t in self.quarantine.items() if t>now)}
        if self.search and self.search.pair:
            obs['task']='空中先抵达配对巡检点并回报；地面收到配对无人机报告后到同一点复核，再回传确认。之后继续分区巡检。'
        if tool=='select_search_sector':obs.update(search_candidates=search_candidates,search_knowledge=self.search.snapshot())
        if tool=='approach_report':obs.update(response_candidates=self.response_candidates(),response_distance=math.dist(self.own['position'][:2],self.known_target['position'][:2]),report_age=now-self.known_target['sim_time'])
        return {'tool':tool,'observation':obs}

    def apply_model_call(self,name,args,model_receipt,now):
        self.now=now
        if not model_receipt or model_receipt.get('owner')!=self.id:raise ValueError('model receipt identity denied')
        request=self.model_request(now)
        if not request or name!=request['tool']:raise ValueError('tool not valid in current protocol phase')
        if name in ('begin_search','offer_support','approach_report') and args:raise ValueError('unexpected arguments')
        if name=='begin_search':self.started=True;self.start_receipt=copy.deepcopy(model_receipt);self.phase='searching'
        elif name=='offer_support':self.volunteered=True;self.phase='offering';self.last_emit.pop('bid',None)
        elif name=='approach_report':
            self.response_receipt=copy.deepcopy(model_receipt);self.phase='verifying_report';self.event('cooperation_report_response_started',target=copy.deepcopy(self.known_target),own_position=copy.deepcopy(self.own['position']),response_candidates=self.response_candidates(),model_receipt=copy.deepcopy(model_receipt))
        elif name=='select_search_sector':
            if set(args)!={'sector_id'} or self.search is None:raise ValueError('invalid search arguments')
            self.search.select(args['sector_id'],model_receipt,now);self.phase='searching'
        elif name=='propose_team':
            members={r:args.get(r) for r in ROLES}
            if set(args)!=set(ROLES) or not self._valid_members(members):raise ValueError('invalid coalition members')
            bids=self.eligible_bids()
            if any(a not in bids or bids[a]['costs'].get(r) is None for r,a in members.items()):raise ValueError('member did not offer a feasible role')
            p={'id':f'C1:{self.epoch+1}:{self.id}','epoch':self.epoch+1,'leader':self.id,'members':members}
            self._adopt(p);self.emit('PROPOSE',{'proposal':p,'summary':'模型提出联合角色合同 '+str(members)})
        elif name in ('accept_team','commit_team'):
            if set(args)!={'proposal_id'} or not self.proposal or args['proposal_id']!=self.proposal['id']:raise ValueError('stale proposal')
            p=self.proposal
            if name=='accept_team':
                role=self.role()
                if role is None or self._costs().get(role) is None:raise ValueError('own role not feasible')
                self.accepted=True;self.accept_receipt=copy.deepcopy(model_receipt);self.phase='preparing'
                body={'proposal_id':p['id'],'role':role,'summary':self.id+'接受角色 '+role,'response_id':model_receipt.get('response_id')}
                self.acks[self.id]=dict(body,received_at=now);self.emit('ACK',body)
            else:
                if not self.all_ready():raise ValueError('all members must accept and be physically ready')
                self.commit_received=True;self.emit('COMMIT',{'proposal_id':p['id'],'summary':'全部就位，提交联合执行合同'})
        self.receipts.append(copy.deepcopy(model_receipt));self.last_model_action=name
        self.event('cooperation_model_action',name=name,args=copy.deepcopy(args),model_receipt=copy.deepcopy(model_receipt),status='succeeded')
        return {'status':'succeeded','skill':name,'phase':self.phase}

    def advance(self,now,own_state,visible_target,*,maintenance_pending=False):
        self.now=now;self.own=copy.deepcopy(own_state)
        if self.initial is None:self.initial=copy.deepcopy(own_state['position'])
        if self.search:self.search.advance(now,own_state)
        if not self.started:return {'skill':'hold','reason':'awaiting_model_start'}
        if visible_target:
            if self.report_received_at is None:self.report_received_at=now
            if self.own_seen is None or now-self.own_seen['sim_time']>.35:self.lock_since=now;self.lock_announced=False
            self.own_seen=copy.deepcopy(visible_target)
            if not self.known_target or visible_target['sim_time']>=self.known_target['sim_time']:self.known_target=copy.deepcopy(visible_target)
            if self.leader is None:
                self.leader=self.id;self.epoch=max(1,self.epoch);self.emit('CFP',{'target':visible_target,'summary':'发现移动目标，请邻域成员报价并组队'})
                self.event('cooperation_target_discovered',target=copy.deepcopy(visible_target))
            if self.kind=='aerial' and not self.lock_announced and now-self.lock_since>=self.cfg.get('minimum_lock_seconds',0.):
                self.lock_announced=True;self.event('cooperation_target_lock_acquired',target=copy.deepcopy(visible_target),continuous_seconds=now-self.lock_since)
            if self.kind=='aerial' and self.due('sighting',1.):self.emit('SIGHTING',{'target':visible_target,'summary':'原生观测更新，供搜索与候选资格使用'})
        if self.search and self.leader==self.id and self.known_target and self.due('cfp_refresh',2.):self.emit('CFP',{'target':self.known_target,'summary':'目标已发现，邻域协商与报告续传'})
        if self.volunteered and self.due('bid',1.):
            body={'costs':self._costs(),'kind':self.kind,'summary':self.id+'发布自身可达性/预计路径成本'}
            if self.clear_core_mode() and self.kind=='aerial' and self.known_target:body['approach_distance']=math.dist(self.own['position'][:2],self.known_target['position'][:2])
            self.bids[self.id]=dict(copy.deepcopy(body),received_at=now);self.last_emit.setdefault('first_bid',now);self.emit('BID',body)
        role=self.role()
        if self.proposal and self.accepted:
            p=self.proposal
            if role=='tracker' and self.own_seen and now-self.own_seen['sim_time']<=.3 and self.due('obs',.2):
                self.observations[p['id']]=copy.deepcopy(self.own_seen);self.emit('OBS',{'proposal_id':p['id'],'members':list(p['members'].values()),'target':self.own_seen,'summary':'主跟踪者持续发送原生目标观测'})
            target=self.current_target()
            waiting_for_release = bool(maintenance_pending and target and role != 'tracker' and
                                       math.dist(own_state['position'][:2], target['position'][:2]) < 8.)
            if target is None and self.phase in ('running','synchronizing'):
                self._abort('stale_tracker_data');return {'skill':'hold','reason':'stale_tracker_data'}
            ready=False;error=None
            if target:
                error=0. if role=='tracker' else math.dist(own_state['position'][:2],formation_goal(target['position'],role,self.cfg.get('radius',1.8)))
                ready=error<=self.cfg.get('ready_tolerance',.32) and not waiting_for_release
            if self.due('ready',.25):
                body={'proposal_id':p['id'],'ready':ready,'position_error':error,'summary':self.id+('已到位' if ready else '正在就位')}
                self.readies[self.id]=dict(body,received_at=now);self.emit('READY',body)
            if self.commit_received and ready:
                if self.due('commit_ack',.4):
                    body={'proposal_id':p['id'],'summary':self.id+'确认同一联合合同'};self.commit_acks[self.id]=dict(body,received_at=now);self.emit('COMMIT_ACK',body)
                if all(a in self.commit_acks and now-self.commit_acks[a]['received_at']<=2 for a in p['members'].values()):
                    if self.phase!='running':self.phase='running';self.go_count+=1;self.event('cooperation_go',proposal=copy.deepcopy(p),model_receipt=copy.deepcopy(self.accept_receipt))
                elif self.phase!='running':self.phase='synchronizing'
            if self.phase=='running' and any(a not in self.readies or now-self.readies[a]['received_at']>2. for a in p['members'].values()):
                self._abort('required_member_heartbeat_expired');return {'skill':'hold','reason':'required_member_heartbeat_expired'}
            if not target:return {'skill':'hold','reason':'waiting_for_tracker'}
            if waiting_for_release:return {'skill':'hold','reason':'waiting_for_h1_passage_report'}
            if role=='tracker':goal=target['position'][:2]+[own_state['position'][2]]
            else:goal=formation_goal(target['position'],role,self.cfg.get('radius',1.8))
            return {'skill':'move','target':goal,'origin':copy.deepcopy(self.accept_receipt),'proposal_id':p['id'],'role':role}
        if self.phase=='paused' and now<self._cooldown:return {'skill':'hold','reason':self.last_reason}
        if self.clear_core_mode() and self.kind=='aerial' and self.known_target:
            if self.continue_search():return self.search.command()
            if self.id in self.response_candidates() and self.response_receipt:
                self.phase='verifying_report'
                return {'skill':'move','target':self.known_target['position'][:2]+[own_state['position'][2]],'origin':copy.deepcopy(self.response_receipt),'role':'report_verification'}
            return {'skill':'hold','reason':'awaiting_report_response_model_or_bids'}
        if self.kind=='aerial' and self.known_target:
            center=self.known_target['position'];index=list(self.fleet).index(self.id);angle=index*2.399
            return {'skill':'move','target':[center[0]+1.8*math.cos(angle),center[1]+1.8*math.sin(angle),own_state['position'][2]],'origin':self.start_receipt,'role':'observer_backup'}
        if self.search and self.continue_search():return self.search.command()
        if self.search and self.known_target:return {'skill':'hold','reason':'supporting_joint_team'}
        goals=self.cfg.get('search_goals',{}).get(self.id,[])
        if goals:
            goal=goals[int(now/5)%len(goals)];return {'skill':'move','target':list(goal),'origin':self.start_receipt,'role':'search'}
        return {'skill':'hold','reason':'standby'}

    def snapshot(self):
        target=self.current_target();p=self.proposal
        return {'id':self.id,'phase':self.phase,'role':self.role(),'leader':self.leader,'proposal':copy.deepcopy(p),
                'tracker_age':self.now-target['sim_time'] if target else None,'known_target':copy.deepcopy(self.known_target),
                'accepted':self.accepted,'ready':bool(self.readies.get(self.id,{}).get('ready')),'go_count':self.go_count,'pause_count':self.pause_count,
                'last_reason':self.last_reason,'last_explanation':self.last_explanation,'last_model_action':self.last_model_action,
                'search':self.search.snapshot() if self.search else None,'response_candidate':self.id in self.response_candidates(),'response_committed':bool(self.response_receipt),'lock_valid':bool(self.kind=='aerial' and self.own_seen and self.now-self.own_seen['sim_time']<=.5 and self.lock_since is not None and self.now-self.lock_since>=self.cfg.get('minimum_lock_seconds',0.))}


class ContainmentJudge:
    def __init__(self,settings):
        self.cfg=settings;self.hold_seconds=0.;self.hold_start=None;self.hold_position=None;self.last_time=None;self.complete=False
    def update(self,now,states,target,views,*,allow_hold=True):
        reason='no_consistent_joint_contract';proposal=next((v.get('proposal') for v in views.values() if v.get('phase')=='running' and v.get('proposal')),None)
        valid=bool(proposal);error=None;inside=False;displacement=0.
        if proposal:
            ids=proposal['members'];valid=all(a in states and a in views and views[a].get('phase')=='running' and views[a].get('proposal')==proposal and views[a].get('tracker_age') is not None and views[a]['tracker_age']<=self.cfg.get('max_target_age',1.) for a in ids.values())
            if valid:
                vertices=np.array([states[ids[r]]['position'][:2] for r in ROLES[1:]]);point=np.array(target[:2]);cross=[]
                for a,b in zip(vertices,np.roll(vertices,-1,axis=0)):
                    d=b-a;q=point-a;cross.append(d[0]*q[1]-d[1]*q[0])
                area=abs(np.linalg.det(np.stack([vertices[1]-vertices[0],vertices[2]-vertices[0]])))
                inside=area>.1 and (all(v>=0 for v in cross) or all(v<=0 for v in cross))
                error=max(math.dist(states[ids[r]]['position'][:2],formation_goal(target,r,self.cfg.get('radius',1.8))) for r in ROLES[1:])
                valid=inside and error<=self.cfg.get('position_tolerance',.35);reason='tracking_formation' if valid else 'physical_formation_not_ready'
        valid = valid and allow_hold
        if not allow_hold:
            reason = 'waiting_for_h1_passage_report'
        if valid:
            if self.hold_start is None:self.hold_start=now;self.hold_position=list(target)
            self.hold_seconds=now-self.hold_start;displacement=math.dist(target[:2],self.hold_position[:2])
            self.complete=self.hold_seconds>=self.cfg.get('hold_seconds',10.) and displacement>=self.cfg.get('minimum_target_displacement',.25)
        else:self.hold_start=None;self.hold_position=None;self.hold_seconds=0.;self.complete=False
        self.last_time=now
        return {'enclosed':bool(valid),'inside_measured_polygon':bool(inside),'formation_error_max':error,'hold_seconds':self.hold_seconds,'hold_displacement':displacement,'complete':self.complete,'reason':reason,'proposal':copy.deepcopy(proposal)}
