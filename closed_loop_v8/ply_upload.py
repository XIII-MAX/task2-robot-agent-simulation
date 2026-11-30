"""Stream desktop PLY uploads and run the existing import in a persistent worker."""

import argparse
import base64
import binascii
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import uuid

from .scene_catalog import catalog, verify_selected_scene
from .scene_physics_import import REQUIRED_ASSETS, file_hash, read_index
from tools_v8.import_ply_scene import atomic_json


MIB = 1024 * 1024
MAX_UPLOAD_BYTES = 4 * 1024 * MIB
MAX_HEADER_BYTES = 64 * 1024
SCALE_HEADER_BYTES = 16 * 1024
ACTIVE = ('uploading', 'processing')
JOB_ID = re.compile(r'[a-f0-9]{32}')


class UploadError(ValueError):
    def __init__(self, message, status=400):
        super().__init__(message)
        self.status = status


def read_scale(value):
    if not value:
        return None
    if len(value) > SCALE_HEADER_BYTES:
        raise UploadError('尺度证据文件过大')
    try:
        data = json.loads(base64.b64decode(value, validate=True))
    except (binascii.Error, UnicodeError, ValueError) as exc:
        raise UploadError('尺度证据必须是有效的 JSON 文件') from exc
    if not isinstance(data, dict):
        raise UploadError('尺度证据必须是 JSON 对象')
    return data


def validate_ply_header(prefix, size):
    match = re.search(rb'(?m)^end_header\r?\n', prefix)
    if not match:
        raise UploadError('没有找到有效的 PLY 文件头')
    try:
        lines = prefix[:match.start()].decode('ascii').splitlines()
        if lines[:2] != ['ply', 'format binary_little_endian 1.0']:
            raise ValueError('unsupported encoding')
        count, fields, element = 0, [], None
        for line in lines[2:]:
            parts = line.split()
            if parts[:1] == ['element']:
                element = parts[1]
                if element == 'vertex':
                    count = int(parts[2])
            elif parts[:1] == ['property'] and element == 'vertex':
                if len(parts) != 3 or parts[1] != 'float':
                    raise ValueError('unsupported vertex property')
                fields.append(parts[2])
        required = {'x','y','z','opacity','f_dc_0','f_dc_1','f_dc_2',
                    'scale_0','scale_1','scale_2','rot_0','rot_1','rot_2','rot_3'}
        if count < 1 or not required <= set(fields) or len(set(fields)) != len(fields):
            raise ValueError('missing Gaussian vertex properties')
        if match.end() + count * len(fields) * 4 > size:
            raise UploadError('PLY 数据长度与文件头不符，请重新选择完整文件')
    except UploadError:
        raise
    except (UnicodeError, ValueError, IndexError) as exc:
        raise UploadError('请选择二进制小端格式的 3D Gaussian PLY 文件') from exc


def reusable_index(project, default_index, digest):
    candidates = []
    for entry in catalog(project, default_index):
        try:
            index, config = read_index(entry['index'])
            if index.get('source_ply_sha256') != digest:
                continue
            scene = json.loads(config.read_text(encoding='utf-8'))
            if not all(scene.get(key) and Path(scene[key]).is_file() for key in REQUIRED_ASSETS):
                continue
            verify_selected_scene(entry)
        except (OSError, ValueError, KeyError, TypeError):
            continue
        rank = (bool(scene.get('collision_coverage_report')), bool(index.get('physics_import')))
        candidates.append((rank, str(Path(entry['index']).resolve())))
    return max(candidates)[1] if candidates else None


class PlyUploads:
    def __init__(self, project, default_index):
        self.project = Path(project).resolve()
        self.default_index = Path(default_index).resolve()
        self.root = Path(os.environ.get('ATLAS_PLY_IMPORT_ROOT',
                        self.project.parent/'runtime'/'atlas-ply-desktop-imports')).resolve()

    def status(self):
        latest = self.root/'latest.json'
        if not latest.is_file():
            return {'phase':'idle'}
        job = json.loads(latest.read_text(encoding='utf-8'))['id']
        if not JOB_ID.fullmatch(job):
            raise ValueError('无效的导入记录')
        record = json.loads((self.root/job/'job.json').read_text(encoding='utf-8'))
        if record['phase'] in ACTIVE and not self.busy():
            return dict(record, phase='failed', error='导入进程中断，请重新提交文件')
        return record

    def busy(self):
        import fcntl

        with (self.root/'active.lock').open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return True
        return False

    def receive(self, stream, size, label, scale_header=None):
        import fcntl

        if size < 1:
            raise UploadError('请选择有效的 PLY 文件')
        if size > MAX_UPLOAD_BYTES:
            raise UploadError('单个 PLY 文件最大为 4 GiB', 413)
        label = label.strip()
        if not 1 <= len(label) <= 80 or any(ord(char)<32 for char in label):
            raise UploadError('请输入 1–80 字的场景名称')
        scale = read_scale(scale_header)
        self.root.mkdir(parents=True, exist_ok=True)
        with (self.root/'active.lock').open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise UploadError('已有场景正在导入，请等待本次验收完成', 409) from exc
            if shutil.disk_usage(self.root).free < size:
                raise UploadError('开发机可用空间不足，无法接收该文件', 507)
            length = min(size, MAX_HEADER_BYTES)
            prefix = stream.read(length)
            if len(prefix) != length:
                raise UploadError('文件上传中断，请重新提交')
            validate_ply_header(prefix, size)
            job_id = uuid.uuid4().hex
            job = self.root/job_id
            job.mkdir()
            record = dict(id=job_id, scene_id='ply_'+job_id, label=label, phase='uploading')
            atomic_json(job/'job.json', record)
            atomic_json(self.root/'latest.json', {'id':job_id})
            pending = job/'source.ply.part'
            try:
                with pending.open('xb') as file:
                    file.write(prefix)
                    remaining = size-length
                    while remaining:
                        block = stream.read(min(4*MIB, remaining))
                        if not block:
                            raise UploadError('文件上传中断，请重新提交')
                        file.write(block)
                        remaining -= len(block)
                pending.replace(job/'source.ply')
                if scale is not None:
                    atomic_json(job/'scale_evidence.json', scale)
                record.update(phase='processing', stage='checking_source')
                atomic_json(job/'job.json', record)
                with (job/'worker.log').open('a') as log:
                    subprocess.Popen([sys.executable,'-u','-m','closed_loop_v8.ply_upload',
                                      str(self.project),str(self.default_index),str(job)],
                                     cwd=self.project, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                     start_new_session=True, pass_fds=(lock.fileno(),))
            except (OSError, ValueError) as exc:
                pending.unlink(missing_ok=True)
                message = str(exc) if isinstance(exc, UploadError) else '上传或导入进程启动失败，请重试'
                atomic_json(job/'job.json',dict(record, phase='failed', error=message))
                raise UploadError(message, exc.status if isinstance(exc, UploadError) else 500) from exc
            return record


def worker(project, default_index, job):
    record_path = job/'job.json'
    record = json.loads(record_path.read_text(encoding='utf-8'))
    source = job/'source.ply'
    try:
        settings = project/'config/platform.json'
        platform = json.loads(settings.read_text(encoding='utf-8')) if settings.is_file() else {}
        gpu = os.environ.get('ATLAS_PLY_IMPORT_GPU',str(platform.get('ply_import_gpu',0)))
        command = [sys.executable,'-u','-m','tools_v8.import_ply_scene',
                   '--source-ply',str(source),'--scene-id',record['scene_id'],'--label',record['label'],
                   '--output',str(job/'prepared'),'--physics-gpu',gpu]
        scale = job/'scale_evidence.json'
        if scale.is_file():
            command.extend(('--scale-evidence',str(scale)))
        else:
            cached = reusable_index(project, default_index, file_hash(source))
            if cached:
                command.extend(('--prepared-index',cached))
        record.update(stage='prepare_scene')
        atomic_json(record_path,record)
        failure = '导入未完成，请检查 PLY 文件和尺度证据'
        with subprocess.Popen(command,cwd=project,stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT,text=True,encoding='utf-8',errors='replace') as child:
            for line in child.stdout:
                print(line,end='',flush=True)
                if line.startswith('PLY_IMPORT_STAGE '):
                    record['stage'] = line.split(maxsplit=1)[1].strip()
                    atomic_json(record_path,record)
                elif 'NO_METRIC_REFERENCE' in line:
                    failure = '当前 PLY 缺少可靠的尺度参考，请补充同一场景的尺度证据 JSON 后重试'
                elif line.startswith(('ValueError:', 'RuntimeError:', 'FileNotFoundError:', 'CalledProcessError:')):
                    failure = line.split(':',1)[1].strip()[:260] or failure
            if child.wait():
                raise UploadError(failure)
        record.update(phase='ready',stage='registered')
    except (ValueError, OSError) as exc:
        record.update(phase='failed',error=str(exc)[:280])
    finally:
        atomic_json(record_path,record)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('project',type=Path)
    parser.add_argument('default_index',type=Path)
    parser.add_argument('job',type=Path)
    args=parser.parse_args()
    worker(args.project,args.default_index,args.job)
