"""A single injected incident with sensor provenance and model-requested response."""
import copy
import math


def mission_duration_allowed(value,config):
    limit=max(600.,float(config.get('mission_seconds',600)))
    return type(value) in (int,float) and math.isfinite(value) and 5<=value<=limit


class IncidentMission:
    def __init__(self,config,physics,gateway,tasks,log):
        self.config=config;self.definition=copy.deepcopy(config['incident']);self.physics=physics;self.gateway=gateway;self.tasks=tasks;self.log=log
        self.original_tasks=copy.deepcopy(tasks);self.timeline=[];self.reports={a:{} for a in tasks};self.completed=False
        self.id=self.definition.get('id','A1');self.interrupted=set();self._events=set();self._candidate_cache=None
        self.obj={'id':self.id,'position':list(self.definition['position']),'status':'unverified','active':False,
                  'classification':self.definition.get('classification','疑似违规堆放设备箱'),'observed_by':[]}
        gateway.objects[self.id]=self.obj;gateway.incident_mission=self

    def event(self,name,phase,actor=None,**data):
        row={'event':name,'phase':phase,'sim_time':self.gateway.now,**data}
        if actor:row['agent_id']=actor
        self.timeline.append(copy.deepcopy(row));self.log.write(**row)

    def tick(self,sim_time):
        if not self.obj['active'] and sim_time>=self.definition.get('activate_at',20.):
            self.obj['active']=True;self.obj['injected_at']=sim_time;self.physics.set_incident_state('active')
            self.event('incident_injected','surveying',source='explicit simulation scenario injection; not a model detection')

    def interrupt(self,actor):
        self.gateway.set_epoch(actor,self.gateway.epochs[actor]+1);self.interrupted.add(actor)

    def candidates(self,refresh=False):
        if not refresh and self._candidate_cache and self.gateway.now-self._candidate_cache[0]<.5:return copy.deepcopy(self._candidate_cache[1])
        result=[]
        for actor in self.tasks:
            if not actor.startswith('G'):continue
            candidate=self.physics.response_candidate(actor,self.obj)
            if candidate:result.append(copy.deepcopy(candidate))
        result=sorted(result,key=lambda x:x['path_length_m']);self._candidate_cache=(self.gateway.now,copy.deepcopy(result));return result

    def public_object(self,source):
        obj=copy.deepcopy(self.obj);obj['observation_source']=source
        obj['candidate_responders']=self.candidates() if not obj.get('assigned_actor') else []
        if obj.get('assigned_actor'):
            obj['approach_position']=self.obj['approach_position'][:]
        return obj

    def observe(self,actor):
        if not self.obj['active'] or not self.physics.incident_visible(actor,self.obj):return []
        if actor not in self.obj['observed_by']:
            self.obj['observed_by'].append(actor)
            if 'detected_by' not in self.obj:
                self.obj.update(status='suspected',detected_by=actor,detected_at=self.gateway.now)
                self.interrupt(actor)
                self.event('incident_detected','reporting',actor,object_id=self.id,
                           source='camera frustum + actual PhysX line of sight + simulator semantic label; not VLM recognition')
        return [self.public_object('camera_frustum_physx_semantic')]

    def receive_report(self,receiver,sender,objects):
        for obj in objects:
            if obj.get('id')!=self.id or sender not in self.obj['observed_by']:continue
            self.reports[receiver][self.id]=copy.deepcopy(self.obj)
            key=('reported',receiver)
            if key not in self._events:
                self._events.add(key);self.event('incident_report_delivered','reporting',sender,destination=receiver,object_id=self.id)

    def reported(self,actor):
        result=[]
        for obj in self.reports[actor].values():
            row=copy.deepcopy(obj);row['observation_source']='a2a_report'
            row['candidate_responders']=[] # A report is not authority to claim direct detection.
            result.append(row)
        return result

    def assign(self,actor,object_id,responder):
        if object_id!=self.id or actor not in self.obj['observed_by']:raise ValueError('incident_not_observed')
        if self.obj.get('assigned_actor'):raise ValueError('incident_already_assigned')
        candidate=next((x for x in self.candidates(refresh=True) if x['actor']==responder),None)
        if candidate is None:raise ValueError('responder_not_reachable')
        self.obj.update(assigned_actor=responder,assigned_by=actor,assigned_at=self.gateway.now,
                        approach_position=candidate['approach_position'][:])
        if responder!=actor:self.interrupt(responder)
        self.physics.authorize_incident_response(responder,candidate['approach_position'])
        task=copy.deepcopy(self.original_tasks[responder]);task.update(incident_id=self.id,waypoint=candidate['approach_position'][:],
            instruction=f'{actor}已请求你处理异常{self.id}。中断巡检，前往可达复核位，verify取得证据，再isolate标记隔离；随后继续全部剩余巡检点。')
        self.tasks[responder]=task;self.log.write(event='task_reassigned',agent_id=responder,sim_time=self.gateway.now,task=copy.deepcopy(task))
        self.event('incident_assigned','responding',actor,object_id=self.id,responder=responder,
                   candidates=self.candidates(),approach_position=candidate['approach_position'])
        return {'assigned_actor':responder,'object_id':self.id,'approach_position':candidate['approach_position'][:]}

    def verify(self,actor,object_id):
        if object_id!=self.id or self.obj.get('assigned_actor')!=actor:raise ValueError('assigned_to_peer')
        state=self.physics.state(actor)
        if state['kind']!='ground' or math.dist(state['position'],self.obj['position'])>self.gateway.operation_range:raise ValueError('out_of_inspection_range')
        evidence=self.physics.inspection_evidence(actor,self.obj)
        if not evidence:return False
        if actor not in self.obj['observed_by']:self.obj['observed_by'].append(actor)
        self.obj.update(status='verified',verified_by=actor,verified_at=self.gateway.now,evidence=copy.deepcopy(evidence))
        self.event('incident_verified','isolating',actor,object_id=self.id,evidence=copy.deepcopy(evidence))
        return True

    def contain(self,actor,object_id):
        if object_id!=self.id or self.obj.get('assigned_actor')!=actor:raise ValueError('assigned_to_peer')
        if self.obj['status']!='verified':raise ValueError('verification_required')
        self.obj.update(status='contained',contained_at=self.gateway.now,resolution='已标记隔离，等待人工处理；未修复或搬走异常物')
        self.physics.set_incident_state('contained')
        task=copy.deepcopy(self.original_tasks[actor]);task['instruction']='异常已标记隔离；恢复巡检，完成所有剩余分配点。'+task['instruction']
        self.tasks[actor]=task;self.log.write(event='task_reassigned',agent_id=actor,sim_time=self.gateway.now,task=copy.deepcopy(task))
        self.event('incident_contained','resuming',actor,object_id=self.id,resolution=self.obj['resolution'])

    def on_navigation(self,actor,receipt):
        if self.obj['status']=='contained' and actor==self.obj.get('assigned_actor') and 'resumed_at' not in self.obj:
            self.obj['resumed_at']=self.gateway.now
            self.event('patrol_resumed','surveying',actor,object_id=self.id,model_receipt=copy.deepcopy(receipt))

    def ready_to_complete(self,progress):
        owner_progress=progress.get('actors',{}).get(self.obj.get('assigned_actor'),{})
        no_remaining=bool(owner_progress) and owner_progress.get('visited',0)>=owner_progress.get('total',1)
        if not progress['complete'] or self.obj['status']!='contained' or ('resumed_at' not in self.obj and not no_remaining):return False
        coverage=progress.get('coverage')
        return bool(coverage) and all(x['fraction']>=self.config.get('completion_coverage_fraction',.999) for x in coverage.values())

    def mark_complete(self):
        if not self.completed:self.completed=True;self.event('incident_mission_completed','completed')

    def snapshot(self):
        status=self.obj['status'];phase='completed' if self.completed else 'surveying'
        if not self.completed and self.obj['active'] and self.obj.get('detected_by'):
            phase='surveying' if 'resumed_at' in self.obj else 'resuming' if status=='contained' else 'isolating' if status=='verified' else 'responding' if self.obj.get('assigned_actor') else 'reporting'
        public={k:copy.deepcopy(self.obj[k]) for k in ('id','active','status','classification','detected_by','detected_at','assigned_actor','assigned_by','verified_at','contained_at','resumed_at','resolution') if k in self.obj}
        if self.obj.get('detected_by'):public['position']=self.obj['position'][:]
        return {'phase':phase,'incident':public,'timeline':copy.deepcopy(self.timeline),
                'source':'explicit simulated incident; sensor visibility and real model tool actions are separately logged'}
