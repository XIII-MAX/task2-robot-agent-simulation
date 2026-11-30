"""Only registered scene indices may be launched by the local console."""
import json
from pathlib import Path
from .scene_physics_import import check_receipt, read_index, verify_registered_index


def catalog(project,default_index):
    folder=Path(project)/'config'
    path=folder/'scenes.json'
    entries=json.loads(path.read_text(encoding='utf-8'))['scenes'] if path.is_file() else []
    local=folder/'imported_scenes.local.json'
    managed=json.loads(local.read_text(encoding='utf-8'))['scenes'] if local.is_file() else []
    entries.extend(managed)
    if not any(Path(e['index'])==Path(default_index) for e in entries):
        entries.insert(0,{'id':'default','label':'当前场景','index':str(default_index),'description':''})
    if len({e['id'] for e in entries})!=len(entries):raise ValueError('duplicate scene id')
    policy=folder/'scene_physics_legacy.json'
    legacy=json.loads(policy.read_text(encoding='utf-8')) if policy.is_file() else None
    for entry in entries:
        entry['physics_policy']=legacy if legacy is not None else ({} if entry in managed else None)
    return entries


def verify_selected_scene(entry):
    try:
        return verify_registered_index(entry['index'],entry.get('physics_policy'))
    except (OSError,KeyError,TypeError) as exc:
        raise ValueError('场景索引或物理资产不可用，请重新导入 PLY') from exc


def is_available(entry):
    index=Path(entry['index'])
    if not index.is_file():
        return False
    policy=entry.get('physics_policy')
    if policy is None or str(index.resolve()) in policy:
        return True
    try:
        data,config=read_index(index)
        check_receipt(data,config,verify_files=False)
        return config.is_file()
    except (OSError,ValueError,KeyError,TypeError):
        return False


def public_catalog(entries,default_index):
    return [{'id':e['id'],'label':e['label'],'description':e.get('description',''),
             'available':is_available(e),'default':Path(e['index'])==Path(default_index)} for e in entries]
