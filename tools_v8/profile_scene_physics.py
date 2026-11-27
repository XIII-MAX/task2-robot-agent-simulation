"""Create a new scene index with a verified physics rate and reuse existing geometry."""
import argparse
import hashlib
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('index', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--patrol-hz', type=int, choices=(60, 120), required=True)
    args = parser.parse_args()
    source = args.index.resolve()
    index = json.loads(source.read_bytes())
    raw_config = index['scene_config']
    config_path = (source.parent / raw_config).resolve()
    raw = config_path.read_bytes()
    hashes = index['artifact_sha256']
    old_key = raw_config if raw_config in hashes else str(config_path)
    if hashes.get(old_key) != hashlib.sha256(raw).hexdigest():
        raise ValueError('source scene config does not match the indexed checksum')
    config = json.loads(raw)
    config['physics_steps_per_tick'] = args.patrol_hz // 30
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    scene = output / 'scene_config.json'
    scene.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding='utf-8')
    index['scene_config'] = str(scene)
    hashes.pop(old_key)
    hashes[str(scene)] = hashlib.sha256(scene.read_bytes()).hexdigest()
    destination = output / 'scene_index.json'
    destination.write_text(json.dumps(index, ensure_ascii=False, indent=2), encoding='utf-8')
    print(destination)


if __name__ == '__main__':
    main()
