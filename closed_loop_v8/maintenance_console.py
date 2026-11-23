"""Keep the maintenance worker and its replay independent from the patrol run."""

from datetime import datetime, timezone
import json
import re
import subprocess
import sys
import threading
from uuid import uuid4

from .telemetry import JsonlCache


RUN_ID = re.compile(r'maintenance_\d{8}T\d{6}Z_[0-9a-f]{8}')
IMAGE_NAME = re.compile(r'frames/(?:U1_)?\d{6}\.jpg')


def read_json(path):
    try:
        return json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {}


class MaintenanceConsole:
    def __init__(self, project, profiles, scene_index=None):
        self.project = project
        self.profile_path = profiles
        self.scene_index = scene_index
        self.root = project / 'runs' / 'maintenance'
        self.pointer = self.root / 'current.json'
        self.process = None
        self.lock = threading.RLock()
        self.frames = JsonlCache()
        self.stop_requested = False

    def start(self, task='clearance'):
        if task not in ('clearance', 'joint'):
            raise ValueError('未知厂区任务')
        if task == 'joint' and self.scene_index is None:
            raise ValueError('联合任务需要 scene_002 场景配置')
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                raise ValueError('已有通道清障仿真正在运行')
            self.root.mkdir(parents=True, exist_ok=True)
            started = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
            run = f'maintenance_{started}_{uuid4().hex[:8]}'
            command = [sys.executable, '-u', '-m', 'tools_v8.run_maintenance_live', '--mode', 'live',
                       '--gpu', '1', '--llm-config', str(self.profile_path), '--output', str(self.root / run)]
            if self.scene_index:
                command.extend(['--factory-scene-index', str(self.scene_index)])
            if task == 'joint':
                command.append('--joint-factory')
            with (self.root / (run + '.log')).open('wb') as log:
                self.process = subprocess.Popen(
                    command,
                    cwd=self.project, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
            pending = self.pointer.with_suffix('.tmp')
            pending.write_text(json.dumps({'run': run, 'task': task}), encoding='utf-8')
            pending.replace(self.pointer)
            self.frames.retain([])
            self.stop_requested = False
            return {'run_id': run, 'phase': 'starting'}

    def stop(self):
        with self.lock:
            process = self.process
            if process is None or process.poll() is not None:
                return {'stopped': True}
            self.stop_requested = True
            process.terminate()
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=3)
        return {'stopped': True}

    def state(self):
        with self.lock:
            pointer = read_json(self.pointer)
            run = pointer.get('run', '')
            if not RUN_ID.fullmatch(run):
                return {'phase': 'idle', 'running': False}
            root = self.root / run
            current = read_json(root / 'state.json')
            summary = read_json(root / 'summary.json')
            running = self.process is not None and self.process.poll() is None
            phase = current.get('phase', 'starting')
            if not running:
                phase = 'complete' if summary.get('passed') else 'stopped' if self.stop_requested else 'failed'
            return dict(current, phase=phase, run_id=run, running=running, summary=summary,
                        task=pointer.get('task', 'clearance'))

    def recording(self, run):
        root = self.run_path(run)
        if not read_json(root / 'summary.json').get('passed'):
            return {'frames': []}
        messages = read_json(root / 'state.json').get('messages', [])
        return {'frames': self.frames.read(root / 'frames.jsonl'), 'messages': messages}

    def run_path(self, run):
        if not RUN_ID.fullmatch(run):
            raise ValueError('无效的通道清障演示编号')
        return self.root / run

    def image(self, run, name):
        if not IMAGE_NAME.fullmatch(name):
            raise ValueError('无效的演示画面名称')
        return (self.run_path(run) / name).read_bytes()
