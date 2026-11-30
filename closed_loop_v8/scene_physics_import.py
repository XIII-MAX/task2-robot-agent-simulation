"""Verify the physical assets and native acceptance of an imported PLY scene."""

import hashlib
import json
from pathlib import Path


RECEIPT_VERSION = 1
REQUIRED_ASSETS = ('scene_usd', 'terrain_npz', 'obstacle_mesh_npz', 'navigation_map')


def file_hash(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def read_index(path):
    index = Path(path).resolve()
    data = json.loads(index.read_text(encoding='utf-8'))
    config = (index.parent/Path(data['scene_config'])).resolve()
    return data, config


def physics_files(config, scene):
    files = {'scene_config': Path(config).resolve()}
    for key in REQUIRED_ASSETS:
        value = scene.get(key)
        if not isinstance(value, str) or not value:
            raise ValueError(f'PLY import requires {key}')
        files[key] = Path(value).resolve()
    for name, obj in scene.get('source_object_colliders', {}).items():
        files['source_object:'+name] = Path(obj['usd']).resolve()
    return files


def check_receipt(data, config, *, verify_files=True):
    receipt = data.get('physics_import')
    if not isinstance(receipt, dict) or receipt.get('version') != RECEIPT_VERSION:
        raise ValueError('PLY 场景缺少首次导入物理验收，请执行 import_ply_scene')
    if receipt.get('source_ply_sha256') != data.get('source_ply_sha256') or not data.get('source_ply_sha256'):
        raise ValueError('PLY 导入验收与源文件不匹配')
    native = receipt.get('native')
    if (not isinstance(native, dict) or native.get('native_physx') is not True or native.get('passed') is not True
            or not native.get('terrain_ray_hits') or not native.get('obstacle_ray_hits')
            or native.get('ground_contact') is not True):
        raise ValueError('PLY 场景尚未通过 PhysX 碰撞验收')
    scene = json.loads(Path(config).read_text(encoding='utf-8'))
    files = physics_files(config, scene)
    hashes = receipt.get('asset_sha256')
    if (not isinstance(hashes, dict) or set(hashes) != set(files)
            or not native.get('config_sha256') or native['config_sha256'] != hashes['scene_config']
            or scene.get('source_ply_sha256', data['source_ply_sha256']) != data['source_ply_sha256']
            or any(not p.is_file() for p in files.values())
            or (verify_files and any(file_hash(p) != hashes[k] for k,p in files.items()))):
        raise ValueError('场景物理资产已变化，请重新完成 PLY 导入验收')
    return receipt


def verify_registered_index(path, legacy):
    data, config = read_index(path)
    if not config.is_file():
        raise ValueError('场景配置文件不可用，请重新导入 PLY')
    if legacy is not None:
        previous = legacy.get(str(Path(path).resolve()))
        accepted_legacy = (previous and file_hash(path) == previous['index_sha256']
                           and file_hash(config) == previous['config_sha256'])
        if not accepted_legacy:
            check_receipt(data, config)
    return str(config)
