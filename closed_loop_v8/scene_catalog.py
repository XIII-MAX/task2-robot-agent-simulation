"""Only registered scene indices may be launched by the local console."""
import json
from pathlib import Path


def catalog(project,default_index):
    path=Path(project)/'config/scenes.json'
    entries=json.loads(path.read_text(encoding='utf-8'))['scenes'] if path.is_file() else []
    if not any(Path(e['index'])==Path(default_index) for e in entries):
        entries.insert(0,{'id':'default','label':'当前场景','index':str(default_index),'description':''})
    if len({e['id'] for e in entries})!=len(entries):raise ValueError('duplicate scene id')
    return entries


def public_catalog(entries,default_index):
    return [{'id':e['id'],'label':e['label'],'description':e.get('description',''),
             'available':Path(e['index']).is_file(),'default':Path(e['index'])==Path(default_index)} for e in entries]
