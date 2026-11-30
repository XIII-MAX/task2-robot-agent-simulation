"""Prepare, verify, and register a PLY scene for the ATLAS console."""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile

from closed_loop_v8.scene_physics_import import (
    RECEIPT_VERSION, check_receipt, file_hash, physics_files, read_index,
)


def atomic_json(path, value):
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write('\n')
    temporary.replace(path)


def seal(data, config, output, gpu):
    print('PLY_IMPORT_STAGE verify_ply_import_physics',flush=True)
    files = physics_files(config, json.loads(config.read_text(encoding='utf-8')))
    hashes = {key:file_hash(path) for key,path in files.items()}
    with tempfile.TemporaryDirectory(prefix='physx-import-',dir=output) as folder:
        report = Path(folder)/'result.json'
        log = output/'ply_physics_import.log'
        with log.open('w', encoding='utf-8') as stream:
            result = subprocess.run([sys.executable,'-u','-m','tools_v8.verify_ply_import_physics',
                                     '--config',str(config),'--output',str(report),'--gpu',str(gpu)],
                                    stdout=stream,stderr=subprocess.STDOUT)
        if result.returncode or not report.is_file():
            raise ValueError(f'PLY 导入物理验收失败，详见 {log}')
        native = json.loads(report.read_text(encoding='utf-8'))
    data['physics_import'] = dict(version=RECEIPT_VERSION,source_ply_sha256=data['source_ply_sha256'],
                                  native=native,asset_sha256=hashes)
    check_receipt(data,config)
    return data


def register(project, scene_id, label, index):
    import fcntl

    folder = Path(project)/'config'
    path = folder/'imported_scenes.local.json'
    with (folder/'imported_scenes.local.lock').open('a', encoding='utf-8') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        data = json.loads(path.read_text(encoding='utf-8')) if path.is_file() else {'scenes':[]}
        static = json.loads((folder/'scenes.json').read_text(encoding='utf-8'))['scenes']
        row = dict(id=scene_id,label=label,index=str(index),
                   description='已通过地面接触和静态障碍测距的 PhysX 首次导入验收。')
        if scene_id=='default' or any(e['id']==scene_id for e in static):
            raise ValueError(f'scene id already exists: {scene_id}')
        existing = next((e for e in data['scenes'] if e['id']==scene_id), None)
        if existing:
            if existing != row:
                raise ValueError(f'scene id already exists: {scene_id}')
            return
        data['scenes'].append(row)
        atomic_json(path,data)


def prepare_index(args, source, output):
    source_hash = file_hash(source)
    index = output/'scene_index.json'
    if index.is_file() and read_index(index)[0].get('source_ply_sha256') != source_hash:
        raise ValueError('choose a fresh output location for a different PLY')
    if args.prepared_index:
        data,config = read_index(args.prepared_index)
        if data.get('source_ply_sha256') != source_hash:
            raise ValueError('prepared scene belongs to another source PLY')
        data['scene_config'] = str(config)
        seal(data,config,output,args.physics_gpu)
        atomic_json(index,data)
    else:
        from tools_v8.prepare_full_scene import run as prepare
        prepare(args)
    data,config = read_index(index)
    if data.get('source_ply_sha256') != source_hash or file_hash(source) != source_hash:
        raise ValueError('source PLY changed during first import')
    check_receipt(data,config)
    return index


def run(args):
    import fcntl

    project = Path(args.project).resolve()
    output = Path(args.output).resolve()
    source = Path(args.source_ply).resolve()
    if source.suffix.lower() != '.ply':
        raise ValueError('expected a PLY source file')
    if not args.scene_id or not args.scene_id.isascii() or not args.scene_id.replace('_','').replace('-','').isalnum():
        raise ValueError('scene id must use letters, digits, underscores, or hyphens')
    output.mkdir(parents=True, exist_ok=True)
    with (output/'ply_import.lock').open('a',encoding='utf-8') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        index=prepare_index(args,source,output)
        print('PLY_IMPORT_STAGE register_scene',flush=True)
        register(project,args.scene_id,args.label,index)
    print(f'PLY_IMPORT_REGISTERED {index}',flush=True)
    return index


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-ply',required=True)
    parser.add_argument('--scene-id',required=True)
    parser.add_argument('--label',required=True)
    parser.add_argument('--output',required=True)
    parser.add_argument('--project',default=str(Path(__file__).resolve().parents[1]))
    parser.add_argument('--prepared-index')
    parser.add_argument('--physics-gpu',type=int,default=0)
    parser.add_argument('--visual')
    parser.add_argument('--metric-model')
    parser.add_argument('--reference-index')
    parser.add_argument('--scale-evidence')
    parser.add_argument('--robots',type=int,default=10)
    parser.add_argument('--step',type=float,default=.2)
    parser.set_defaults(reuse_root=None,adopt_config=None)
    run(parser.parse_args())
