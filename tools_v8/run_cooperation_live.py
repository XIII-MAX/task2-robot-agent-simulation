"""Launch real-model cooperation only from a native preflight of the same source/config."""
import argparse,hashlib,json
from pathlib import Path
from urllib.request import Request,urlopen
from tools_v8.launch_demo import resolve_scene_index
from tools_v8.verify_cooperation_run import verify,require

def launch(index,preflight):
    config=Path(resolve_scene_index(index));root=Path(preflight).resolve();proof=verify(root,live=False);manifest=json.loads((root/'manifest.json').read_text())
    require(hashlib.sha256(config.read_bytes()).hexdigest()==manifest.get('scene_config_sha256'),'preflight config differs')
    fingerprints=manifest.get('source_sha256',{});require(len(fingerprints)>=4,'preflight source binding unavailable; rerun native preflight')
    project=Path(__file__).resolve().parents[1]
    for name,expected in fingerprints.items():require((project/'closed_loop_v8'/name).is_file() and hashlib.sha256((project/'closed_loop_v8'/name).read_bytes()).hexdigest()==expected,'source changed after native preflight: '+name)
    catalog=json.loads((project/'config/scenes.json').read_text())['scenes'];entry=next((x for x in catalog if Path(x['index']).resolve()==Path(index).resolve()),None)
    require(entry,'scene must be registered');cfg=json.loads(config.read_text());payload={'scene':entry['id'],'mission':cfg['mission']}
    with urlopen(Request('http://127.0.0.1:31880/api/start',data=json.dumps(payload).encode(),headers={'Content-Type':'application/json'}),timeout=20) as response:return json.load(response)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--scene-index',required=True);p.add_argument('--native-preflight',required=True);a=p.parse_args();print(json.dumps(launch(a.scene_index,a.native_preflight)),flush=True)
