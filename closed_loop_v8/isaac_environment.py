"""MCP-style skill and A2A message boundaries for the physical environment.

Methods execute on the simulation main thread. The optional loopback HTTP
server queues requests; a worker never invokes an Isaac API directly.
"""
import copy
import json
import math
import queue
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from .agent import TOOLS
from .view_transport import VIEW_MIME, pack_view


class IsaacEnvironment:
    def __init__(self,gateway,sensor_radius,mission_policy=None):
        self.gateway=gateway;self.sensor_radius=sensor_radius
        self.policy=mission_policy or {};self.communication_range=float(self.policy.get('communication_range_m',12.))
        if not math.isfinite(self.communication_range) or self.communication_range<=0:raise ValueError('invalid communication range')
        self.inboxes={a:[] for a in gateway.epochs};self.seen=set();self.queue=queue.Queue(maxsize=64)
        self.server=None;self.stop_requested=False;self.mission_stop=threading.Event()
        self.communication_calls={}
        self.restart_requested=None;self.restart_root=None;self.ready_to_restart=False
        self.operator_command = None

    def sense(self,actor):
        state=self.gateway.physics.state(actor)
        radius=self.sensor_radius[state['kind']]
        incident=getattr(self.gateway,'incident_mission',None)
        if incident:
            direct=incident.observe(actor);objects={o['id']:o for o in incident.reported(actor)};objects.update({o['id']:o for o in direct});objects=list(objects.values())
        else:
            objects=[copy.deepcopy(o) for o in self.gateway.objects.values()
                     if math.dist(state['position'][:2],o['position'][:2])<=radius]
        return {'self':state,'objects':objects,'messages':copy.deepcopy(self.inboxes[actor]),
                'sensor_mode':'camera_frustum_physx_semantic_and_a2a_reports' if incident else 'structured_local_range','sim_time':self.gateway.now}

    def acknowledge(self,actor,message_ids):
        self.inboxes[actor]=[m for m in self.inboxes[actor] if m['messageId'] not in set(message_ids)]

    def broadcast(self,actor,payload,call_id,epoch):
        identity=actor+'-'+call_id
        fingerprint=json.dumps({'payload':payload,'epoch':epoch},sort_keys=True,allow_nan=False)
        existing=self.communication_calls.get(identity)
        if existing:
            if existing['fingerprint']!=fingerprint:return {'status':'rejected','reason':'action_id_collision'}
            return {'status':'succeeded','duplicate':True,'delivered':[]}
        if identity in self.gateway.actions:return {'status':'rejected','reason':'action_id_collision'}
        if type(epoch) is not int or self.gateway.epochs.get(actor)!=epoch:return {'status':'rejected','reason':'stale_epoch'}
        from closed_loop_v3.a2a import message as a2a_message
        delivered=[]
        for receiver in self.inboxes:
            if actor==receiver or math.dist(self.gateway.physics.state(actor)['position'][:2],self.gateway.physics.state(receiver)['position'][:2])>self.communication_range:continue
            envelope=a2a_message(data=copy.deepcopy(payload),role='ROLE_AGENT')
            envelope.update(messageId=identity,source=actor,destination=receiver,sim_time=self.gateway.now,channel=self.policy.get('communication_channel','neighbor'))
            self.send_message(actor,envelope);delivered.append(envelope)
        self.communication_calls[identity]={'fingerprint':fingerprint}
        return {'status':'succeeded','communication':True,'delivered':delivered}

    def rpc(self,actor,method,params):
        if actor not in self.gateway.epochs:raise ValueError('unknown robot actor')
        if method in ('initialize','server/discover'):
            return {'serverInfo':{'name':'physical-robot-skills','version':'8.0'},'capabilities':{'tools':{}},'protocolVersion':'2025-11-25'}
        if method=='tools/list':
            tools=[{'name':x['function']['name'],'description':x['function']['description'],
                    'inputSchema':x['function']['parameters']} for x in TOOLS if x['function']['name']!='communicate'
                   and (getattr(self.gateway,'incident_mission',None) or x['function']['name'] not in ('assign_response','isolate'))]
            tools.extend([{'name':'scene_sense','description':'Local observations only','inputSchema':{'type':'object'}},
                          {'name':'scene_move','description':'Asynchronous physical navigation','inputSchema':{'type':'object'}},
                          {'name':'scene_action_status','description':'Read an owned action','inputSchema':{'type':'object'}}])
            return {'tools':tools}
        if method!='tools/call':raise ValueError('unsupported method')
        args=copy.deepcopy(params.get('arguments',{}));name=params.get('name')
        if args.pop('agent_id',actor)!=actor:result={'status':'rejected','reason':'identity_denied'}
        elif name in ('scene_sense','observe'):result=self.sense(actor)
        elif name=='scene_action_status':result=self.gateway.get(actor,args.get('action_id'))
        else:
            name={'scene_move':'navigate','scene_stop':'stop','scene_execute':'verify'}.get(name,name)
            action_id=args.pop('action_id',actor+'-'+uuid.uuid4().hex)
            epoch=args.pop('epoch',self.gateway.epochs[actor])
            if action_id in self.communication_calls:result={'status':'rejected','reason':'action_id_collision'}
            else:
                result=self.gateway.submit(actor,{'agent_id':actor,'action_id':action_id,'epoch':epoch,'skill':name,'args':args})
                if name=='assign_response' and result.get('status')=='succeeded' and getattr(self.gateway,'incident_mission',None):
                    obj=copy.deepcopy(self.gateway.objects[result['object_id']])
                    delivery=self.broadcast(actor,{'objects':[obj],'message':f"{actor}请求{result['assigned_actor']}复核异常{obj['id']}；其他机器人继续巡检。"},'dispatch-'+action_id,epoch)
                    result['delivered']=delivery.get('delivered',[])
        return {'content':[{'type':'text','text':json.dumps(result)}],'structuredContent':result,
                'isError':result.get('status') in ('rejected','failed')}

    def send_message(self,actor,message):
        if actor!=message.get('source') or actor not in self.gateway.epochs:raise ValueError('message identity denied')
        destination=message.get('destination')
        if destination not in self.inboxes or destination==actor:raise ValueError('invalid recipient')
        if math.dist(self.gateway.physics.state(actor)['position'][:2],self.gateway.physics.state(destination)['position'][:2])>self.communication_range:
            raise ValueError('not a current neighbor')
        key=(actor,message['messageId'],destination)
        if key in self.seen:return {'duplicate':True}
        if len(self.seen)>=8192:raise ValueError('message dedup budget exhausted')
        canonical=copy.deepcopy(message)
        for part in canonical.get('parts',[]):
            if isinstance(part.get('data'),dict):
                for field in ('objects','message'):
                    if field in part['data']:canonical[field]=copy.deepcopy(part['data'][field])
        self.seen.add(key);self.inboxes[destination].append(canonical)
        incident=getattr(self.gateway,'incident_mission',None)
        if incident:incident.receive_report(destination,actor,canonical.get('objects',[]))
        self.inboxes[destination]=self.inboxes[destination][-32:]
        return {'received':True}

    def process_requests(self, *, idle_wait=0):
        for index in range(16):
            try:
                job=self.queue.get(timeout=idle_wait) if index==0 and idle_wait else self.queue.get_nowait()
            except queue.Empty:break
            fn,event,box,deadline=job
            try:
                if time.monotonic()>deadline:raise TimeoutError('request expired before execution')
                box['result']=fn()
            except Exception as exc:box['error']=str(exc)
            finally:event.set()

    def serve(self,port=31850):
        environment=self
        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):self.request_main('GET')
            def do_POST(self):self.request_main('POST')
            def request_main(self,method):
                content_type='application/json'
                try:
                    size=int(self.headers.get('Content-Length','0'))
                    if size>65536:raise ValueError('request too large')
                    body=json.loads(self.rfile.read(size)) if size else {}
                    actor=self.headers.get('X-Agent-ID','')
                    def execute():
                        if self.path=='/health':return {'ok':True,'mode':'physical','sim_time':environment.gateway.now}
                        if self.path=='/snapshot' and method=='GET':
                            return {'agents':{a:environment.gateway.physics.state(a) for a in environment.gateway.epochs},'objects':environment.gateway.objects}
                        if self.path=='/view' and method=='POST':return environment.gateway.physics.inspect_view(body)
                        if self.path=='/sensor' and method=='POST':
                            return environment.gateway.physics.sensor_snapshot(body.get('actor'),getattr(environment.gateway.physics,'sensor_time',environment.gateway.now),body.get('camera_mode','onboard'))
                        if self.path=='/operator-command' and method=='POST':
                            if (environment.operator_command is None or environment.ready_to_restart
                                    or environment.stop_requested or environment.mission_stop.is_set()):
                                raise ValueError('单机指令仅在实时巡检任务运行期间可用。')
                            return environment.operator_command(body)
                        if self.path=='/mission' and method=='POST':
                            from pathlib import Path
                            import re
                            if not environment.ready_to_restart or environment.restart_root is None:raise ValueError('worker is not ready for a new mission')
                            output=Path(body.get('output','')).resolve();root=Path(environment.restart_root).resolve()
                            if output.parent.parent!=root or output.name!='recording' or not re.fullmatch(r'platform_[A-Za-z0-9_]+',output.parent.name) or output.exists():
                                raise ValueError('invalid mission output')
                            if not isinstance(body.get('mission'),str) or not 1<=len(body['mission'].strip())<=2000:raise ValueError('invalid mission')
                            seconds=body.get('seconds',120)
                            from .incident import mission_duration_allowed
                            if not mission_duration_allowed(seconds,environment.policy):raise ValueError('invalid duration')
                            continuous=body.get('continuous_patrol',False)
                            from .exploration import supports_continuous_patrol
                            if type(continuous) is not bool or (continuous and not supports_continuous_patrol(environment.policy)):
                                raise ValueError('invalid continuous patrol mode')
                            environment.restart_requested={'output':str(output),'mission':body['mission'].strip(),'seconds':seconds,'continuous_patrol':continuous}
                            environment.ready_to_restart=False
                            return {'accepted':True,'warm':True}
                        if self.path=='/mcp':
                            result=environment.rpc(actor,body['method'],body.get('params',{}))
                            return {'jsonrpc':'2.0','id':body.get('id'),'result':result}
                        if self.path=='/rpc' and body.get('method')=='SendMessage':
                            return {'jsonrpc':'2.0','id':body.get('id'),'result':environment.send_message(actor,body['params']['message'])}
                        if self.path=='/stop-mission' and method=='POST':
                            if not environment.policy.get('cooperation',{}).get('patrol_only') or environment.restart_root is None:
                                raise ValueError('resident mission stop is not enabled')
                            environment.mission_stop.set()
                            return {'accepted':True}
                        if self.path=='/close':
                            environment.stop_requested=True
                            environment.mission_stop.set()
                            return {'closed':True}
                        raise ValueError('unsupported route')
                    event=threading.Event();box={};deadline=time.monotonic()+10
                    environment.queue.put_nowait((execute,event,box,deadline))
                    if not event.wait(10):raise TimeoutError('simulation request timeout')
                    if 'error' in box:raise ValueError(box['error'])
                    result=box['result']
                    if self.path=='/view' and 'h264' in result:
                        data=pack_view(result)
                        content_type=VIEW_MIME
                    else:data=json.dumps(result).encode()
                    self.send_response(200)
                except Exception as exc:
                    data=json.dumps({'error':type(exc).__name__,'message':str(exc)}).encode();self.send_response(400)
                self.send_header('Content-Type',content_type);self.send_header('Content-Length',str(len(data)));self.end_headers();self.wfile.write(data)
            def log_message(self,*args):pass
        self.server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
        threading.Thread(target=self.server.serve_forever,daemon=True).start()
        return self.server.server_port

    def close(self):
        if self.server:self.server.shutdown();self.server.server_close()
