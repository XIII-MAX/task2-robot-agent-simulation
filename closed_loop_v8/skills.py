"""Main-thread action authority with identity, distance and idempotency checks."""
import copy
import json
import math
import numpy as np
from .scene_automation import NavigationError

TERMINAL={'succeeded','failed','canceled','timeout','rejected'}


class SkillGateway:
    def __init__(self,physics,objects,bounds=(-20,20,-20,20),arrival=.35,operation_range=1.,ground_reference_z=0.,altitude_range=(.4,10.)):
        self.physics=physics;self.bounds=bounds;self.arrival=arrival;self.operation_range=operation_range
        if not math.isfinite(ground_reference_z) or len(altitude_range)!=2 or not all(math.isfinite(v) for v in altitude_range) or not 0<altitude_range[0]<altitude_range[1]:
            raise ValueError('invalid relative flight envelope')
        self.ground_reference_z=ground_reference_z;self.altitude_range=altitude_range
        for p in objects.values():
            if len(p)!=3 or any(type(x) not in (int,float) or not math.isfinite(x) for x in p):raise ValueError('invalid object coordinates')
        self.objects={o:{'id':o,'position':list(p),'status':'unverified'} for o,p in objects.items()}
        self.actions={};self.epochs={a:1 for a in physics.positions} if hasattr(physics,'positions') else {a:1 for a in physics.robots}
        self.now=0.;self.events=[];self.leases={}

    def _reject(self,request,reason):
        return {'action_id':request.get('action_id'),'agent_id':request.get('agent_id'),'status':'rejected','reason':reason}

    def get(self,actor,action_id):
        action=self.actions.get(action_id)
        if action is None or action['agent_id']!=actor:return {'status':'rejected','reason':'not_owned'}
        return copy.deepcopy({k:v for k,v in action.items() if not k.startswith('_')})

    def submit(self,actor,request):
        if not isinstance(request,dict):return {'status':'rejected','reason':'invalid_request'}
        try:
            if actor!=request.get('agent_id') or actor not in self.epochs:return self._reject(request,'identity_denied')
            action_id=request.get('action_id')
            if not isinstance(action_id,str) or not action_id or len(action_id)>160:return self._reject(request,'invalid_action_id')
            fingerprint=json.dumps(request,sort_keys=True,allow_nan=False)
            if action_id in self.actions:
                existing=self.actions[action_id]
                return self.get(actor,action_id) if existing['_fingerprint']==fingerprint else self._reject(request,'action_id_collision')
            if type(request.get('epoch')) is not int or request['epoch']!=self.epochs[actor]:return self._reject(request,'stale_epoch')
            skill=request.get('skill');args=request.get('args',{})
            if skill not in ('navigate','verify','mark_safe','stop','assign_response','isolate') or not isinstance(args,dict):return self._reject(request,'unknown_skill')
            if skill=='stop':
                if args:return self._reject(request,'invalid_arguments')
                for a in list(self.actions.values()):
                    if a['agent_id']==actor and a['status']=='running':self.cancel(actor,a['action_id'])
                self.physics.stop(actor)
                self.epochs[actor]+=1
            elif any(a['agent_id']==actor and a['status']=='running' for a in self.actions.values()):
                return self._reject(request,'agent_busy')
            state=self.physics.state(actor)
            if len(state['position'])!=3 or not np.isfinite(state['position']).all():return self._reject(request,'invalid_robot_pose')
            if skill=='navigate':
                if set(args)!= {'target'}:return self._reject(request,'invalid_arguments')
                if not isinstance(args['target'],list) or any(type(x) not in (int,float) or not math.isfinite(x) for x in args['target']):
                    return self._reject(request,'invalid_target')
                target=np.asarray(args['target'],dtype=float)
                if target.shape not in ((2,),(3,)) or not np.isfinite(target).all():return self._reject(request,'invalid_target')
                x0,x1,y0,y1=self.bounds
                if not (x0<=target[0]<=x1 and y0<=target[1]<=y1):return self._reject(request,'outside_bounds')
                if len(target)==3 and not (self.altitude_range[0]<=target[2]-self.ground_reference_z<=self.altitude_range[1]):return self._reject(request,'invalid_altitude')
                if state['kind']=='ground' and len(target)==3:return self._reject(request,'ground_target_requires_xy')
            dispatch=None
            incident=getattr(self,'incident_mission',None)
            if skill=='assign_response':
                if set(args)!={'object_id','responder'} or incident is None:return self._reject(request,'unsupported_incident_dispatch')
                try:dispatch=incident.assign(actor,args['object_id'],args['responder'])
                except ValueError as exc:return self._reject(request,str(exc))
            if skill in ('verify','mark_safe','isolate'):
                if set(args)!={'object_id'} or args['object_id'] not in self.objects:return self._reject(request,'unknown_object')
                if state['kind']!='ground':return self._reject(request,'capability_denied')
                obj=self.objects[args['object_id']]
                if skill=='isolate' and (incident is None or args['object_id']!=incident.id):return self._reject(request,'unsupported_incident')
                if incident and args['object_id']==incident.id and skill=='mark_safe':return self._reject(request,'use_isolate_for_incident')
                if obj.get('assigned_actor',actor)!=actor:return self._reject(request,'assigned_to_peer')
                if math.dist(state['position'],obj['position'])>self.operation_range:return self._reject(request,'out_of_range')
                if skill in ('mark_safe','isolate') and obj['status']!='verified':return self._reject(request,'verification_required')
                if obj['status'] in ('safe','contained'):return self._reject(request,'object_terminal')
                lease=self.leases.get(obj['id'])
                if lease:return self._reject(request,'object_leased')
                self.leases[obj['id']]=action_id
            action=copy.deepcopy(request)
            action.update(status='succeeded' if skill in ('stop','assign_response') else 'running',started=self.now,
                          deadline=self.now+45.,_fingerprint=fingerprint,_last_position=state['position'],_last_progress=self.now)
            self.actions[action_id]=action
            if dispatch:action.update(dispatch)
            if skill=='navigate':
                try:
                    motion=self.physics.move(actor,args['target'])
                    if isinstance(motion,dict) and 'eta_seconds' in motion:
                        action['deadline']=self.now+max(45.,min(1800.,float(motion['eta_seconds'])*2+15))
                except NavigationError as error:
                    self._finish(action,'failed',str(error))
                    return self.get(actor,action_id)
                except Exception:
                    self._finish(action,'failed','controller_unavailable')
                    return self.get(actor,action_id)
            self.events.append(self.get(actor,action_id))
            return self.get(actor,action_id)
        except (TypeError,ValueError,KeyError,OverflowError):return self._reject(request,'invalid_arguments')

    def _finish(self,action,status,reason=None):
        action['status']=status;action['finished']=self.now
        if reason:action['reason']=reason
        oid=action.get('args',{}).get('object_id')
        if self.leases.get(oid)==action['action_id']:self.leases.pop(oid)
        self.physics.stop(action['agent_id'])
        self.events.append(self.get(action['agent_id'],action['action_id']))

    def cancel(self,actor,action_id):
        action=self.actions.get(action_id)
        if not action or action['agent_id']!=actor:return {'status':'rejected','reason':'not_owned'}
        if action['status']=='running':self._finish(action,'canceled')
        return self.get(actor,action_id)

    def set_epoch(self,actor,epoch):
        if epoch<=self.epochs[actor]:raise ValueError('epoch must increase')
        for a in list(self.actions.values()):
            if a['agent_id']==actor and a['status']=='running':self.cancel(actor,a['action_id'])
        self.epochs[actor]=epoch

    def update(self,sim_time):
        if sim_time<self.now:raise ValueError('simulation time moved backwards')
        self.now=float(sim_time)
        for action in self.actions.values():
            if action['status']!='running':continue
            state=self.physics.state(action['agent_id']);p=state['position'];skill=action['skill']
            if len(p)!=3 or not np.isfinite(p).all():
                self._finish(action,'failed','invalid_robot_pose');continue
            oid=action.get('args',{}).get('object_id')
            if oid is not None and (len(self.objects[oid]['position'])!=3 or not np.isfinite(self.objects[oid]['position']).all()):
                self._finish(action,'failed','invalid_object_pose');continue
            if self.now>=action['deadline']:self._finish(action,'timeout');continue
            if skill=='navigate':
                target=action['args']['target'];dim=3 if len(target)==3 else 2
                distance=math.dist(p[:dim],target)
                if distance<=self.arrival and np.linalg.norm(state['velocity'][:dim])<.25:
                    self._finish(action,'succeeded');continue
                if math.dist(p[:dim],action['_last_position'][:dim])>.05:
                    action['_last_position']=p;action['_last_progress']=self.now
                elif self.now-action['_last_progress']>6 and distance>self.arrival:
                    self._finish(action,'failed','blocked')
            elif skill in ('verify','mark_safe','isolate'):
                obj=self.objects[action['args']['object_id']]
                if math.dist(p,obj['position'])>self.operation_range:
                    self._finish(action,'failed','out_of_range');continue
                if self.now-action['started']>=1.2:
                    incident=getattr(self,'incident_mission',None)
                    if incident and oid==incident.id:
                        if skill=='verify' and not incident.verify(action['agent_id'],oid):continue
                        if skill=='isolate':incident.contain(action['agent_id'],oid)
                    else:obj['status']='verified' if skill=='verify' else 'safe'
                    self._finish(action,'succeeded')
