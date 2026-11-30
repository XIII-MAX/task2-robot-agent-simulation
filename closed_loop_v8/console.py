"""Loopback operator console for one actual Isaac/Agent worker."""
import argparse
import hashlib
import bisect
from datetime import datetime,timezone
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import threading
import time
from urllib.parse import parse_qs,urlparse,quote
from urllib.error import HTTPError
from urllib.request import Request,urlopen
import uuid
from .presentation import ControlTimeline,DEFAULT_MISSION
from .telemetry import JsonlCache,communications
from .view_transport import VIEW_MIME
from .scene_catalog import catalog,public_catalog,verify_selected_scene
from .ply_upload import PlyUploads, UploadError


def read_json(path,default=None):
    try:return json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError,ValueError):return default


def read_lines(path):
    try:lines=Path(path).read_text(encoding='utf-8').splitlines()
    except OSError:return []
    result=[]
    for line in lines:
        try:result.append(json.loads(line))
        except ValueError:continue
    return result


def image_path(project,run_id,name,recording=False):
    if not re.fullmatch(r'[A-Za-z0-9_-]+',run_id) or not re.fullmatch(r'frames/(?:[GU]\d+_)?\d{6}\.jpg',name):raise ValueError('invalid recorded image')
    base=Path(project)/'runs'/run_id
    path=(base/'recording' if recording else base)/name
    if not path.is_file():raise ValueError('recorded image unavailable')
    return path


class RunController:
    def __init__(self,project,scene_index,profiles,process_factory=subprocess.Popen,*,worker_port=31859):
        self.project=Path(project).resolve();self.index=Path(scene_index).resolve();self.profiles=Path(profiles).resolve()
        self.spawn=process_factory;self.process=None;self.current=None;self.stop_requested=False;self.lock=threading.RLock();self.log_handle=None
        self.worker_port=worker_port
        self.worker_url=f'http://127.0.0.1:{worker_port}'
        self.stop_thread=None;self.view_lock=threading.Lock()
        self.pointer=self.project/'runs'/'console_current.json'
        self.cache=JsonlCache();self.sensor_cache={};self.active_config=None
        self.active_config_hash=None;self.startup_preview=None
        previous=read_json(self.pointer,{})
        if re.fullmatch(r'platform_[A-Za-z0-9_-]+',previous.get('run','')):
            path=self.project/'runs'/previous['run']
            if path.is_dir():self.current=path

    def start(self,mission,scene_id=None,duration=None):
        if not isinstance(mission,str) or not 1<=len(mission.strip())<=2000:raise ValueError('请输入1～2000字的任务')
        with self.lock:
            previous=self.current
            previous_alive=bool(self.process and self.process.poll() is None)
            previous_complete=bool(previous and (previous/'recording'/'summary.json').is_file())
        entry=next((e for e in self.catalog if (e['id']==scene_id if scene_id is not None
                                               else Path(e['index'])==self.index)),None)
        if entry is None:raise ValueError('未知场景，请先完成 PLY 导入验收')
        config=verify_selected_scene(entry)
        scenario=read_json(config,{})
        from .exploration import supports_continuous_patrol
        continuous=duration is None and supports_continuous_patrol(scenario)
        from .incident import mission_duration_allowed
        if duration is not None and not mission_duration_allowed(duration,scenario):raise ValueError('任务时长需在5秒与场景配置上限之间')
        config_hash=hashlib.sha256(Path(config).read_bytes()).hexdigest()
        seconds=duration if duration is not None else scenario.get('mission_seconds',120)
        summary=read_json(previous/'recording'/'summary.json',{}) if previous else {}
        same_scene=self.active_config==config and self.active_config_hash==config_hash
        warm=previous_alive and previous_complete and same_scene and (summary.get('inference_drained',True) or summary.get('viewer_retained'))
        if previous_alive and previous_complete and not warm:
            self.stop(keep_scene=False)
            if self.stop_thread:self.stop_thread.join(16)
        with self.lock:
            if self.current!=previous or (self.stop_thread and self.stop_thread.is_alive()):
                raise RuntimeError('任务状态已改变，请稍候')
            if self.process and self.process.poll() is None and not warm:raise RuntimeError('已有仿真正在运行，请先停止')
            preview='recording/frames/000000.jpg'
            self.startup_preview=('/image?run='+quote(previous.name)+'&name='+quote(preview)
                                  if same_scene and previous and (previous/preview).is_file() else None)
            run_id='platform_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:6]
            out=self.project/'runs'/run_id;out.mkdir(parents=True,exist_ok=False)
            mission_file=out/'mission.json';mission_file.write_text(json.dumps({'mission':mission.strip()},ensure_ascii=False),encoding='utf-8')
            worker=out/'recording'
            if warm:
                request=Request(self.worker_url+'/mission',data=json.dumps({'mission':mission.strip(),'output':str(worker),'seconds':seconds,'continuous_patrol':continuous}).encode(),headers={'Content-Type':'application/json'})
                with urlopen(request,timeout=12) as response:
                    if not json.load(response).get('accepted'):raise RuntimeError('热启动未被接受')
                self.current=out;self.stop_requested=False;self.sensor_cache.clear()
                self.pointer.write_text(json.dumps({'run':run_id}))
                return {'started':True,'run_id':run_id,'warm':True}
            # Worker creates its output itself; keep operator files in the parent.
            command=[sys.executable,'-u','-m','closed_loop_v8.run_demo','--config',config,'--output',str(worker),
                     '--mode','live','--seconds',str(seconds),'--llm-config',str(self.profiles),'--port',str(self.worker_port),
                     '--mission-file',str(mission_file),'--focus-activity','--keep-viewer','--persistent']
            if continuous:command.append('--continuous-patrol')
            if self.log_handle:self.log_handle.close()
            self.log_handle=(out/'worker.log').open('w',encoding='utf-8')
            self.process=self.spawn(command,cwd=self.project,stdout=self.log_handle,stderr=subprocess.STDOUT)
            self.active_config=config;self.sensor_cache.clear()
            self.active_config_hash=config_hash
            self.current=out;self.stop_requested=False
            self.pointer.write_text(json.dumps({'run':run_id}),encoding='utf-8')
            return {'started':True,'run_id':run_id,'warm':False}

    def prepare(self):
        with self.lock:
            if self.process and self.process.poll() is None:return
            entry=next(e for e in self.catalog if Path(e['index'])==self.index)
            config=verify_selected_scene(entry)
            run_id='platform_preload_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:6]
            out=self.project/'runs'/run_id;out.mkdir(parents=True,exist_ok=False)
            (out/'mission.json').write_text(json.dumps({'prepare_only':True,'mission':''}))
            self.log_handle=(out/'worker.log').open('w',encoding='utf-8')
            command=[sys.executable,'-u','-m','closed_loop_v8.run_demo','--config',config,'--output',str(out/'recording'),
                     '--llm-config',str(self.profiles),'--port',str(self.worker_port),'--keep-viewer','--persistent','--prepare-only']
            self.process=self.spawn(command,cwd=self.project,stdout=self.log_handle,stderr=subprocess.STDOUT)
            self.current=out;self.active_config=config;self.stop_requested=False;self.startup_preview=None
            self.active_config_hash=hashlib.sha256(Path(config).read_bytes()).hexdigest()
            self.pointer.write_text(json.dumps({'run':run_id}))

    @property
    def catalog(self):
        return catalog(self.project,self.index)

    def stop(self, *, keep_scene=True):
        with self.lock:
            if not self.process or self.process.poll() is not None:return {'stopped':True}
            if self.stop_thread and self.stop_thread.is_alive():return {'stopping':True}
            process=self.process;self.stop_requested=True;current=self.current
            root=current/'recording' if current else None
            summary=read_json(root/'summary.json',{}) if root else {}
            soft=keep_scene and root and read_json(root/'manifest.json',{}).get('scene',{}).get('cooperation',{}).get('patrol_only')
            if soft and summary:
                self.stop_requested=False
                return {'stopped':True}
        def request_stop():
            if soft:
                try:
                    req=Request(self.worker_url+'/stop-mission',data=b'{}',headers={'Content-Type':'application/json'})
                    with urlopen(req,timeout=5) as response:
                        accepted=json.load(response).get('accepted')
                    deadline=time.monotonic()+5
                    while accepted and process.poll() is None and time.monotonic()<deadline:
                        if read_json(root/'summary.json',{}).get('viewer_retained'):
                            with self.lock:self.stop_requested=False
                            return
                        time.sleep(.05)
                except (OSError,ValueError):pass
            try:
                with urlopen(Request(self.worker_url+'/close',data=b'{}',headers={'Content-Type':'application/json'}),timeout=2):pass
            except OSError:pass
            deadline=time.monotonic()+8
            while process.poll() is None and time.monotonic()<deadline:time.sleep(.2)
            if process.poll() is None:
                try:process.terminate()
                except ProcessLookupError:pass
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:process.kill();process.wait()
            if current:(current/'stopped.json').write_text('{"stopped_by_user":true}')
        self.stop_thread=threading.Thread(target=request_stop,daemon=True);self.stop_thread.start()
        return {'stopping':True}

    def close(self):
        if self.stop_thread:self.stop_thread.join(16)
        self.stop(keep_scene=False)
        if self.stop_thread:self.stop_thread.join(16)
        if self.log_handle:self.log_handle.close()

    def view(self,command):
        if not self.process or self.process.poll() is not None:raise ValueError('请启动一次实时任务以打开三维查看器')
        if not self.view_lock.acquire(blocking=False):raise ValueError('相机正在渲染，请稍候')
        try:
            with urlopen(Request(self.worker_url+'/view',data=json.dumps(command,allow_nan=False).encode(),headers={'Content-Type':'application/json'}),timeout=12) as response:
                if response.headers.get_content_type()==VIEW_MIME:return response.read()
                return json.load(response)
        except OSError as exc:raise ValueError('相机尚未就绪，等待 Isaac 启动完成后重试') from exc
        finally:self.view_lock.release()

    def sensor(self,command):
        if not self.process or self.process.poll() is not None:raise ValueError('传感器需等待仿真就绪')
        actor=command.get('actor');mode=command.get('camera_mode','onboard')
        if not isinstance(actor,str) or not re.fullmatch(r'[GU]\d+',actor) or mode not in ('onboard','follow'):raise ValueError('无效机器人或相机模式')
        key=(self.current.name,actor,mode);cached=self.sensor_cache.get(key)
        if cached and time.monotonic()-cached[0]<.6:return cached[1]
        if not self.view_lock.acquire(timeout=3.):raise ValueError('相机正在采样，请稍候')
        try:
            request=Request(self.worker_url+'/sensor',data=json.dumps({'actor':actor,'camera_mode':mode}).encode(),headers={'Content-Type':'application/json'})
            with urlopen(request,timeout=15) as response:result=json.load(response)
            self.sensor_cache[key]=(time.monotonic(),result);return result
        except OSError as exc:raise ValueError('传感器初始化中，请稍候') from exc
        finally:self.view_lock.release()

    def command(self, body):
        with self.lock:
            if (not isinstance(body, dict) or not self.current or not self.process
                    or self.process.poll() is not None or self.stop_requested
                    or body.get('run_id') != self.current.name):
                raise ValueError('任务已切换或已停止，请重新打开命令面板。')
        request = Request(self.worker_url+'/operator-command', data=json.dumps(body).encode(),
                          headers={'Content-Type':'application/json'})
        try:
            with urlopen(request, timeout=12) as response:
                return json.load(response)
        except HTTPError as error:
            result = json.load(error)
            raise ValueError(result.get('message', '仿真拒绝了本次指令。')) from error
        except OSError as error:
            raise ValueError('未收到仿真回执，请先查看该机器人的最新状态。') from error

    def state(self,at=None,recorded=False):
        from .atlas_recording import accepted_recording
        with self.lock:
            parent=self.current;process=self.process;stopping=self.stop_requested;preview=self.startup_preview
        archive=accepted_recording(self.project)
        if recorded:
            if archive is None:raise ValueError('已验收实录不可用')
            parent,process,stopping=archive,None,False
            if at is None:at=0
        base={'phase':'idle','mode':'live','mission':DEFAULT_MISSION,'actors':{},'images':{},'frame':None,'run_id':None,'tasks':{},
              'scenes':public_catalog(self.catalog,self.index),'communications':[],'startup':{},
              'accepted_recording':archive.name if archive else None,'recorded_view':recorded,
              'startup_preview':preview if not recorded and at is None else None}
        if parent is None:return base
        root=parent/'recording';manifest=read_json(root/'manifest.json',{});summary=read_json(root/'summary.json',{})
        if manifest.get('scene',{}).get('cooperation'):
            from .cooperation_presentation import cooperation_state
            return cooperation_state(self,base,parent,root,manifest,summary,process,stopping,at)
        self.cache.retain([root/'frames.jsonl',root/'events.jsonl'])
        frames=self.cache.read(root/'frames.jsonl');events=self.cache.read(root/'events.jsonl')
        alive=bool(process and process.poll() is None)
        phase='stopping' if stopping and alive else 'completed' if summary.get('completed') else 'incomplete' if summary and alive else 'running' if alive and frames else 'starting' if alive else 'stopped' if stopping or (parent/'stopped.json').exists() or summary.get('stopped_by_user') else 'failed'
        if alive and read_json(parent/'mission.json',{}).get('prepare_only'):phase='ready' if summary.get('prepared') else 'preparing'
        if frames:
            frame=frames[-1] if at is None else frames[max(0,bisect.bisect_right([f['sim_time'] for f in frames],float(at))-1)]
            t=frame['sim_time'];actors=ControlTimeline(manifest.get('robots',[]),events,manifest.get('tasks')).at(t)
            def image_url(name):return '/image?run='+quote(parent.name)+'&name='+quote('recording/'+name)
            images={'overview':image_url(frame['image']),**{a:image_url(p) for a,p in frame.get('cameras',{}).items()}}
        else:frame=None;t=0.;actors=ControlTimeline(manifest.get('robots',[]),events,manifest.get('tasks')).at(0.);images={}
        public=[]
        for e in events:
            if e.get('sim_time',float('inf'))>t:continue
            if e['event']=='task_received':public.append({'t':e['sim_time'],'actor':e['agent_id'],'text':'收到任务'})
            elif e['event']=='agent_decision_received':public.append({'t':e['sim_time'],'actor':e['agent_id'],'text':e.get('explanation','模型返回动作')})
            elif e['event']=='action_result':public.append({'t':e['sim_time'],'actor':e['agent_id'],'text':e['skill']+' · '+e['status']})
        return dict(base,phase=phase,viewer_available=alive and bool(frames) and bool(manifest.get('scene',{}).get('interactive_view')),worker_alive=alive,run_id=parent.name,mission=manifest.get('mission',read_json(parent/'mission.json',{}).get('mission',DEFAULT_MISSION)),
                    actors=actors,frame=frame,images=images,scene=manifest.get('scene',{}),tasks=manifest.get('tasks',{}),
                    duration=frames[-1]['sim_time'] if frames else 0.,replay=at is not None,events=public[-12:],
                    communications=communications(events,t),startup=read_json(root/'startup.json',{}),patrol=(frame or {}).get('patrol',{}),
                    decision_count=sum(e['event']=='agent_decision_received' and e.get('sim_time',float('inf'))<=t for e in events),
                    providers=sorted({p['provider'] for p in manifest.get('model_profiles',{}).values() if p}),
                    verified=bool(summary.get('completed') and summary.get('model_live_verified')),summary={k:summary[k] for k in ['completed','sim_time','model_live_verified','surface_guard'] if k in summary})


def serve(project,index,profiles,port=31880,prewarm=False,*,worker_port=31859):
    import signal
    def terminate(signum,frame):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,terminate)
    controller=RunController(project,index,profiles,worker_port=worker_port);static=Path(__file__).resolve().parent/'web_console'
    uploads=PlyUploads(project,index)
    class Handler(BaseHTTPRequestHandler):
        def respond(self,status,data,content_type='application/json; charset=utf-8'):
            if not isinstance(data,bytes):data=json.dumps(data,ensure_ascii=False).encode('utf-8')
            self.send_response(status);self.send_header('Content-Type',content_type);self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data)
        def do_GET(self):
            parsed=urlparse(self.path);query=parse_qs(parsed.query)
            try:
                if parsed.path=='/':return self.respond(200,(static/'index.html').read_bytes(),'text/html; charset=utf-8')
                if parsed.path=='/maintenance':
                    self.send_response(302)
                    self.send_header('Location','/')
                    self.end_headers()
                    return
                if parsed.path in ('/console.js','/console.css','/atlas.js','/atlas.css','/browser_scene.js','/ply_import.js'):
                    return self.respond(200,(static/parsed.path[1:]).read_bytes(),'text/javascript; charset=utf-8' if parsed.path.endswith('.js') else 'text/css; charset=utf-8')
                if parsed.path=='/health':return self.respond(200,{'ok':True,'service':'robot-console'})
                if parsed.path=='/api/ply-import':return self.respond(200,uploads.status())
                asset=re.fullmatch(r'/browser-scene/(scene_[0-9]+)/(engine\.mjs|(?:site|coarse)\.sog|terrain\.glb|manifest\.json)',parsed.path)
                if asset:
                    from os import environ
                    root=Path(environ.get('ATLAS_BROWSER_SCENES',project.parent/'runtime'/'atlas-browser-scenes')).resolve()
                    name=asset.group(2);path=(root/asset.group(1)/name).resolve()
                    if not path.is_relative_to(root) or not path.is_file():return self.respond(404,{'error':'浏览器场景尚未准备'})
                    media={'engine.mjs':'text/javascript; charset=utf-8','manifest.json':'application/json','terrain.glb':'model/gltf-binary'}
                    accepts_gzip=any(token.strip().lower()=='gzip' for token in self.headers.get('Accept-Encoding','').split(','))
                    packed=path.with_suffix('.mjs.gz').resolve()
                    gzip_encoded=name=='engine.mjs' and accepts_gzip and packed.is_relative_to(root) and packed.is_file()
                    if gzip_encoded:path=packed
                    with path.open('rb') as stream:
                        self.send_response(200);self.send_header('Content-Type',media.get(name,'application/octet-stream'));self.send_header('Content-Length',str(path.stat().st_size))
                        if name=='engine.mjs':self.send_header('Vary','Accept-Encoding')
                        if gzip_encoded:self.send_header('Content-Encoding','gzip')
                        self.send_header('Cache-Control','private, max-age=86400' if 'v' in query else 'no-store')
                        self.end_headers();shutil.copyfileobj(stream,self.wfile)
                    return
                if parsed.path=='/api/view/stream':
                    if self.headers.get('Upgrade','').lower()!='websocket':return self.respond(400,{'error':'需要 WebSocket 连接'})
                    try:
                        from .view_stream import serve_view_stream
                        return serve_view_stream(self,controller.view)
                    except ImportError:return self.respond(503,{'error':'连续视角连接不可用'})
                if parsed.path=='/api/state':return self.respond(200,controller.state(query.get('at',[None])[0],query.get('recorded',['0'])[0]=='1'))
                if parsed.path=='/api/timeline':
                    from .atlas_recording import accepted_recording, timeline
                    archived=query.get('recorded',['0'])[0]=='1'
                    parent=accepted_recording(project) if archived else controller.current
                    root=parent/'recording' if parent else None
                    summary=read_json(root/'summary.json',{}) if root else {}
                    if not (summary.get('completed') or ((summary.get('continuous_patrol') or {}).get('enabled') and summary.get('stopped_by_user'))):return self.respond(200,{'run_id':parent.name if parent else None,'markers':[]})
                    path=root/'events.jsonl';stat=path.stat()
                    return self.respond(200,{'run_id':parent.name,'markers':timeline(path,stat.st_mtime_ns,stat.st_size)})
                if parsed.path=='/image':
                    run=query.get('run',[''])[0];name=query.get('name',[''])[0]
                    if not re.fullmatch(r'platform_[A-Za-z0-9_-]+',run) or not name.startswith('recording/'):raise ValueError('invalid image route')
                    # Public endpoint serves only recorded JPEGs, never arbitrary run files.
                    inner=name[10:]
                    path=image_path(project,run,inner,recording=True)
                    return self.respond(200,path.read_bytes(),'image/jpeg')
                return self.respond(404,{'error':'页面不存在'})
            except (ValueError,OSError,KeyError):self.respond(400,{'error':'当前数据尚未就绪'})
        def do_POST(self):
            try:
                origin=self.headers.get('Origin');host=self.headers.get('Host')
                if origin and origin!='http://'+host:raise ValueError('请从本机控制台提交操作')
                size=int(self.headers.get('Content-Length','0'))
                parsed=urlparse(self.path)
                if parsed.path=='/api/ply-import':
                    self.close_connection=True
                    if self.headers.get('Transfer-Encoding') or self.headers.get_content_type()!='application/octet-stream':
                        raise UploadError('请通过导入窗口提交 PLY 文件',415)
                    self.connection.settimeout(180)
                    name=parse_qs(parsed.query).get('label',[''])[0]
                    try:
                        result=uploads.receive(self.rfile,size,name,self.headers.get('X-PLY-Scale-Evidence'))
                    except OSError as exc:
                        raise UploadError('上传中断或存储不可用，请重新提交') from exc
                    return self.respond(202,result)
                if not 0<=size<=8192:raise ValueError('请求过长')
                body=json.loads(self.rfile.read(size) or b'{}')
                if self.path=='/api/start':result=controller.start(body.get('mission'),body.get('scene'),body.get('seconds'))
                elif self.path=='/api/stop':result=controller.stop()
                elif self.path=='/api/view':
                    result=controller.view(body)
                    if isinstance(result,bytes):return self.respond(200,result,VIEW_MIME)
                elif self.path=='/api/sensor':result=controller.sensor(body)
                elif self.path=='/api/command':result=controller.command(body)
                else:return self.respond(404,{'error':'操作不存在'})
                self.respond(200,result)
            except UploadError as exc:self.respond(exc.status,{'error':str(exc)})
            except (ValueError,RuntimeError,KeyError) as exc:self.respond(400,{'error':str(exc)})
        def log_message(self,*args):pass
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
    if prewarm:controller.prepare()
    print('ROBOT_CONSOLE_READY',f'http://127.0.0.1:{port}',flush=True)
    try:server.serve_forever()
    finally:
        controller.close()
        server.server_close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--scene-index',required=True);p.add_argument('--llm-config',required=True);p.add_argument('--port',type=int,default=31880)
    p.add_argument('--prewarm',action='store_true')
    p.add_argument('--worker-port',type=int,default=31859)
    a=p.parse_args();serve(Path(__file__).resolve().parents[1],a.scene_index,a.llm_config,a.port,a.prewarm,worker_port=a.worker_port)
