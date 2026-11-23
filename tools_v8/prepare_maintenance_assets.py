"""Cache the published Isaac Sim 5.1 maintenance assets on the simulation host."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import shutil
from urllib.parse import quote, urlencode
from urllib.request import urlopen
from xml.etree import ElementTree


BUCKET = 'https://omniverse-content-production.s3-us-west-2.amazonaws.com'
RELEASE = 'Assets/Isaac/5.1/'
DIRECTORIES = (
    'Isaac/Robots/Unitree/H1/',
    'Isaac/Robots/FrankaRobotics/FrankaPanda/',
    'Isaac/Samples/Policies/H1_Policies/',
)


def list_assets(directory):
    prefix = RELEASE + directory
    query = urlencode({'list-type': '2', 'prefix': prefix})
    with urlopen(f'{BUCKET}/?{query}', timeout=25) as response:
        listing = ElementTree.parse(response)
    if listing.findtext('{*}IsTruncated') != 'false':
        raise RuntimeError(f'incomplete NVIDIA asset inventory for {directory}')
    for row in listing.findall('{*}Contents'):
        key = row.findtext('{*}Key')
        relative = key.removeprefix(RELEASE)
        parts = Path(relative).parts
        if not key.startswith(prefix) or not parts or '..' in parts:
            raise ValueError('unexpected NVIDIA asset path')
        if '.thumbs' not in parts and not Path(relative).name.startswith(('h1_hand_', 'h1_with_hand')):
            yield key, relative, int(row.findtext('{*}Size'))


def download(root, asset):
    key, relative, size = asset
    target = root / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.is_file() and target.stat().st_size == size:
        return
    pending = target.with_suffix(target.suffix + '.part')
    with urlopen(f'{BUCKET}/{quote(key)}', timeout=90) as response, pending.open('wb') as stream:
        shutil.copyfileobj(response, stream)
    if pending.stat().st_size != size:
        raise OSError(f'incomplete asset {relative}')
    pending.replace(target)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    with ThreadPoolExecutor(max_workers=6) as pool:
        groups = list(pool.map(list_assets, DIRECTORIES))
        assets = [asset for group in groups for asset in group]
        list(pool.map(lambda asset: download(args.root, asset), assets))
    (args.root / '.prepared').write_text('Isaac Sim 5.1 maintenance assets\n', encoding='utf-8')
    print(f'Prepared {len(assets)} NVIDIA assets at {args.root}')


if __name__ == '__main__':
    main()
