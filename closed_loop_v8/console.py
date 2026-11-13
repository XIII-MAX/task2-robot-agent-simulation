"""Loopback operator console for one actual Isaac/Agent worker."""
import argparse
import bisect
from datetime import datetime,timezone
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json
from pathlib import Path
import re
import subprocess
import sys
import threading
import time
from urllib.parse import parse_qs,urlparse,quote
from urllib.request import Request,urlopen
import uuid
from .presentation import ControlTimeline,DEFAULT_MISSION
from tools_v8.launch_demo import resolve_scene_index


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
    def __init__(self,project,scene_index,profiles,process_factory=subprocess.Popen):
        self.project=Path(project).resolve();self.index=Path(scene_index).resolve();self.profiles=Path(profiles).resolve()
        self.spawn=process_factory;self.process=None;self.current=None;self.stop_requested=False;self.lock=threading.RLock();self.log_handle=None
        self.stop_thread=None;self.view_lock=threading.Lock()
        self.pointer=self.project/'runs'/'console_current.json'
        previous=read_json(self.pointer,{})
        if re.fullmatch(r'platform_[A-Za-z0-9_-]+',previous.get('run','')):
            path=self.project/'runs'/previous['run']
            if path.is_dir():self.current=path

    def start(self,mission):
        if not isinstance(mission,str) or not 1<=len(mission.strip())<=2000:raise ValueError('请输入1～2000字的任务')
        with self.lock:
            previous_complete=bool(self.current and read_json(self.current/'recording'/'summary.json',{}).get('completed'))
            previous_alive=bool(self.process and self.process.poll() is None)
        if previous_alive and previous_complete:
            self.stop()
            if self.stop_thread:self.stop_thread.join(16)
        with self.lock:
            if self.process and self.process.poll() is None:raise RuntimeError('已有仿真正在运行，请先停止')
            config=resolve_scene_index(self.index);run_id='platform_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:6]
            out=self.project/'runs'/run_id;out.mkdir(parents=True,exist_ok=False)
            mission_file=out/'mission.json';mission_file.write_text(json.dumps({'mission':mission.strip()},ensure_ascii=False),encoding='utf-8')
            worker=out/'recording'
            # Worker creates its output itself; keep operator files in the parent.
            command=[sys.executable,'-u','-m','closed_loop_v8.run_demo','--config',config,'--output',str(worker),
                     '--mode','live','--seconds','120','--llm-config',str(self.profiles),'--port','31859',
                     '--mission-file',str(mission_file),'--focus-activity','--keep-viewer']
            if self.log_handle:self.log_handle.close()
            self.log_handle=(out/'worker.log').open('w',encoding='utf-8')
            self.process=self.spawn(command,cwd=self.project,stdout=self.log_handle,stderr=subprocess.STDOUT)
            self.current=out;self.stop_requested=False
            self.pointer.write_text(json.dumps({'run':run_id}),encoding='utf-8')
            return {'started':True,'run_id':run_id}

    def stop(self):
        with self.lock:
            if not self.process or self.process.poll() is not None:return {'stopped':True}
            if self.stop_thread and self.stop_thread.is_alive():return {'stopping':True}
            process=self.process;self.stop_requested=True;current=self.current
        def request_stop():
            try:
                with urlopen(Request('http://127.0.0.1:31859/close',data=b'{}',headers={'Content-Type':'application/json'}),timeout=2):pass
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
        self.stop()
        if self.stop_thread:self.stop_thread.join(16)
        if self.log_handle:self.log_handle.close()

    def view(self,command):
        if not self.process or self.process.poll() is not None:raise ValueError('请启动一次实时任务以打开三维查看器')
        if not self.view_lock.acquire(blocking=False):raise ValueError('相机正在渲染，请稍候')
        try:
            with urlopen(Request('http://127.0.0.1:31859/view',data=json.dumps(command,allow_nan=False).encode(),headers={'Content-Type':'application/json'}),timeout=12) as response:
                return json.load(response)
        except OSError as exc:raise ValueError('相机尚未就绪，等待 Isaac 启动完成后重试') from exc
        finally:self.view_lock.release()

    def state(self,at=None):
        with self.lock:
            parent=self.current;process=self.process;stopping=self.stop_requested
        base={'phase':'idle','mode':'live','mission':DEFAULT_MISSION,'actors':{},'images':{},'frame':None,'run_id':None,'tasks':{}}
        if parent is None:return base
        root=parent/'recording';manifest=read_json(root/'manifest.json',{});summary=read_json(root/'summary.json',{})
        frames=read_lines(root/'frames.jsonl');events=read_lines(root/'events.jsonl')
        alive=bool(process and process.poll() is None)
        phase='stopping' if stopping and alive else 'completed' if summary.get('completed') else 'running' if alive and frames else 'starting' if alive else 'stopped' if stopping or (parent/'stopped.json').exists() or summary.get('stopped_by_user') else 'failed'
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
        return dict(base,phase=phase,viewer_available=alive and bool(manifest.get('scene',{}).get('interactive_view')),worker_alive=alive,run_id=parent.name,mission=manifest.get('mission',read_json(parent/'mission.json',{}).get('mission',DEFAULT_MISSION)),
                    actors=actors,frame=frame,images=images,scene=manifest.get('scene',{}),tasks=manifest.get('tasks',{}),
                    duration=frames[-1]['sim_time'] if frames else 0.,replay=at is not None,events=public[-12:],
                    decision_count=sum(e['event']=='agent_decision_received' and e.get('sim_time',float('inf'))<=t for e in events),
                    providers=sorted({p['provider'] for p in manifest.get('model_profiles',{}).values() if p}),
                    verified=bool(summary.get('completed') and summary.get('model_live_verified')),summary={k:summary[k] for k in ['completed','sim_time','model_live_verified','surface_guard'] if k in summary})


def serve(project,index,profiles,port=31880):
    import signal
    def terminate(signum,frame):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,terminate)
    controller=RunController(project,index,profiles);static=Path(__file__).resolve().parent/'web_console'
    class Handler(BaseHTTPRequestHandler):
        def respond(self,status,data,content_type='application/json; charset=utf-8'):
            if not isinstance(data,bytes):data=json.dumps(data,ensure_ascii=False).encode('utf-8')
            self.send_response(status);self.send_header('Content-Type',content_type);self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(data)
        def do_GET(self):
            parsed=urlparse(self.path);query=parse_qs(parsed.query)
            try:
                if parsed.path=='/':return self.respond(200,(static/'index.html').read_bytes(),'text/html; charset=utf-8')
                if parsed.path=='/health':return self.respond(200,{'ok':True,'service':'robot-console'})
                if parsed.path=='/api/state':return self.respond(200,controller.state(query.get('at',[None])[0]))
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
                if size>8192:raise ValueError('请求过长')
                body=json.loads(self.rfile.read(size) or b'{}')
                if self.path=='/api/start':result=controller.start(body.get('mission'))
                elif self.path=='/api/stop':result=controller.stop()
                elif self.path=='/api/view':result=controller.view(body)
                else:return self.respond(404,{'error':'操作不存在'})
                self.respond(200,result)
            except (ValueError,RuntimeError,KeyError) as exc:self.respond(400,{'error':str(exc)})
        def log_message(self,*args):pass
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
    print('ROBOT_CONSOLE_READY',f'http://127.0.0.1:{port}',flush=True)
    try:server.serve_forever()
    finally:controller.close();server.server_close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--scene-index',required=True);p.add_argument('--llm-config',required=True);p.add_argument('--port',type=int,default=31880)
    a=p.parse_args();serve(Path(__file__).resolve().parents[1],a.scene_index,a.llm_config,a.port)
