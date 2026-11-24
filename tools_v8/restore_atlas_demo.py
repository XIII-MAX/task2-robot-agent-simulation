"""Restore the versioned scene and robot assets into a portable ATLAS data directory."""

import argparse
import hashlib
import json
import re
from pathlib import Path, PurePosixPath
from tempfile import TemporaryDirectory
from zipfile import ZipFile


MANIFEST = 'atlas-bundle.json'


def restore(bundle, output, project):
    output, project = Path(output).resolve(), Path(project).resolve()
    if output.exists():
        raise ValueError(f'choose a new data directory: {output}')
    output.parent.mkdir(parents=True, exist_ok=True)
    with ZipFile(bundle) as archive, TemporaryDirectory(prefix='.atlas-', dir=output.parent) as temporary:
        manifest = json.loads(archive.read(MANIFEST))
        if manifest['schema'] != 1:
            raise ValueError('unsupported ATLAS bundle format')
        assets = manifest['sha256']
        archive_names = archive.namelist()
        if len(archive_names)!=len(assets)+1 or set(archive_names)!={MANIFEST,*assets}:
            raise ValueError('archive contents and manifest differ')
        stage = Path(temporary)/'data'
        stage.mkdir()
        for name,digest in assets.items():
            relative = PurePosixPath(name)
            if (relative.is_absolute() or not relative.parts or relative.parts[0] not in ('assets','datasets')
                    or '..' in relative.parts or '\\' in name or name!=relative.as_posix()
                    or not re.fullmatch(r'[0-9a-f]{64}',digest)):
                raise ValueError(f'invalid bundled path or digest: {name}')
            target = stage.joinpath(*relative.parts)
            target.parent.mkdir(parents=True,exist_ok=True)
            actual = hashlib.sha256()
            with archive.open(name) as source, target.open('xb') as destination:
                while block := source.read(4*1024*1024):
                    actual.update(block)
                    destination.write(block)
            if actual.hexdigest()!=digest:
                raise ValueError(f'checksum mismatch: {name}')

        origin = manifest['origin'].rstrip('/')+'/'
        old_project = origin+manifest['project'].strip('/')+'/'
        index_name = manifest['scene_index']
        if index_name not in assets:
            raise ValueError('scene index is missing from bundle')
        index = json.loads((stage/index_name).read_text(encoding='utf-8'))
        config_name = index['scene_config'].removeprefix(origin)
        if config_name not in assets:
            raise ValueError('scene configuration is missing from bundle')

        def map_path(path):
            if path.startswith(old_project):
                return (project/path.removeprefix(old_project)).as_posix()
            relative = path.removeprefix(origin)
            if path.startswith(origin) and relative in assets:
                return (output/relative).as_posix()
            return path

        def rebase(value):
            if isinstance(value,dict):
                return {key:rebase(item) for key,item in value.items()}
            if isinstance(value,list):
                return [rebase(item) for item in value]
            return map_path(value) if isinstance(value,str) else value

        config = rebase(json.loads((stage/config_name).read_text(encoding='utf-8')))
        for key in ('scene_usd','terrain_npz','navigation_map','terrain_texture'):
            try:
                relative = Path(config[key]).relative_to(output)
            except (KeyError,ValueError) as error:
                raise ValueError(f'unbundled runtime scene asset: {key}') from error
            if not (stage/relative).is_file():
                raise ValueError(f'missing runtime scene asset: {key}')
        staged_config = stage/'scene_config.json'
        staged_config.write_text(json.dumps(config,ensure_ascii=False,indent=2),encoding='utf-8')
        index['scene_config'] = 'scene_config.json'
        index['artifact_sha256'] = {map_path(path):digest for path,digest in index['artifact_sha256'].items()}
        index['artifact_sha256'][(output/'scene_config.json').as_posix()] = hashlib.sha256(staged_config.read_bytes()).hexdigest()
        for old_path, digest in index['artifact_sha256'].items():
            path = Path(old_path)
            staged = stage/path.relative_to(output) if path.is_relative_to(output) else path
            with staged.open('rb') as stream:
                if hashlib.file_digest(stream,'sha256').hexdigest()!=digest:
                    raise ValueError(f'scene index checksum mismatch: {path.name}')
        (stage/'scene_index.json').write_text(json.dumps(index,ensure_ascii=False,indent=2),encoding='utf-8')
        stage.rename(output)
    return output/'scene_index.json'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bundle',type=Path)
    parser.add_argument('--output',type=Path,default=Path('.atlas-data'))
    args = parser.parse_args()
    print(restore(args.bundle,args.output,Path(__file__).resolve().parents[1]))


if __name__=='__main__':
    main()
