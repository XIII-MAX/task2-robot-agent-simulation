"""Complete the public Carter asset in a derived directory, never the original."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import re
import shutil
import urllib.request


def prepare():
    source=Path('/home/dataset-assist-0/assets/isaac_robots/carter')
    target=Path('/home/dataset-assist-0/assets/derived_robot_models/carter')
    shutil.copytree(source,target,dirs_exist_ok=True)
    base='https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/Robots/NVIDIA/Carter/Props/'
    def download(relative):
        if '..' in Path(relative).parts or Path(relative).is_absolute():raise ValueError('invalid asset path')
        path=target/'Props'/relative
        if not path.exists():
            with urllib.request.urlopen(base+relative,timeout=30) as response:data=response.read()
            path.parent.mkdir(parents=True,exist_ok=True);path.write_bytes(data)
        return str(path)
    download('materials.usd')
    from pxr import Sdf
    material=Sdf.Layer.FindOrOpen(str(target/'Props/materials.usd'))
    textures=sorted(set(re.findall(r'@Textures/([^@]+)@',material.ExportToString())))
    with ThreadPoolExecutor(max_workers=5) as pool:list(pool.map(lambda p:download('Textures/'+p),textures))
    print('ROBOT_ASSET_READY',target/'carter_v1.usd',len(textures),'textures',flush=True)


if __name__=='__main__':prepare()
