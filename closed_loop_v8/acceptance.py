"""Evidence checks independent of native Isaac process exit or mode labels."""
from pathlib import Path
import zipfile
import re
import numpy as np


def validate_mission_assets(config):
    from .physical_contract import validate_contract
    validate_contract(config)
    if config.get('surface_representation','').startswith('full_scene'):
        from .scale_references import require_scene_scale
        require_scene_scale(config.get('scale_evidence',{}),config.get('source_ply_sha256'))
    scene=Path(config.get('scene_usd',''));terrain=Path(config.get('terrain_npz',''))
    if not scene.is_file() or not terrain.is_file():raise ValueError('mission requires scene_usd and terrain_npz')
    try:
        with zipfile.ZipFile(scene) as archive:
            names=archive.namelist()
            if not any(x.endswith('.nurec') and archive.getinfo(x).file_size>0 for x in names):raise ValueError('NuRec payload missing')
            layers=[x for x in names if x.endswith('.usda') and archive.getinfo(x).file_size<4*1024*1024]
            if not any(re.search(r'\bomni:nurec:isNuRecVolume\s*=\s*(?:true|1)\b',archive.read(x).decode('utf-8')) for x in layers):raise ValueError('NuRec Volume missing')
        with np.load(terrain,allow_pickle=False) as data:
            vertices,faces=data['vertices'],data['faces']
            if vertices.ndim!=2 or vertices.shape[1]!=3 or not np.isfinite(vertices).all() or faces.ndim!=2 or faces.shape[1]!=3:
                raise ValueError('invalid collision terrain')
            if config.get('terrain_texture'):
                from PIL import Image
                texture=Path(config['terrain_texture'])
                if not texture.is_file() or 'uv' not in data or data['uv'].shape!=(len(vertices),2) or not np.isfinite(data['uv']).all():
                    raise ValueError('ground texture or UV coordinates are unavailable')
                with Image.open(texture) as im:
                    if min(im.size)<2:raise ValueError('ground texture is empty')
                    im.verify()
    except (OSError,KeyError,zipfile.BadZipFile,UnicodeError) as exc:raise ValueError('mission assets cannot be validated') from exc
    return True


def live_evidence(actions,origins,expected_agents):
    valid={};missing=[]
    for action in actions:
        receipt=origins.get(action['action_id'])
        if receipt and receipt.get('owner')==action['agent_id'] and receipt.get('mode')=='live' and receipt.get('response_id'):
            valid[action['action_id']]=receipt
        else:missing.append(action['action_id'])
    actors={receipt['owner'] for receipt in valid.values()}
    return {'verified':bool(actions) and not missing and set(expected_agents)<=actors,
            'missing_action_receipts':missing,'agents_with_action_receipts':sorted(actors),'action_receipts':valid}
