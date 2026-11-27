"""Publish a compact PlayCanvas view of the same splats and road used by Isaac."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image
import trimesh


def export_terrain(config, output):
    with np.load(config['terrain_npz'], allow_pickle=False) as data:
        mesh = trimesh.Trimesh(data['vertices'], data['faces'], process=False)
        material = trimesh.visual.material.PBRMaterial(
            baseColorTexture=Image.open(config['terrain_texture']).convert('RGB'),
            doubleSided=bool(config.get('terrain_double_sided', True)),
        )
        mesh.visual = trimesh.visual.TextureVisuals(uv=data['uv'], material=material)

    def unlit(tree):
        tree.setdefault('extensionsUsed', []).append('KHR_materials_unlit')
        tree['materials'][0].setdefault('extensions', {})['KHR_materials_unlit'] = {}

    output.write_bytes(trimesh.exchange.gltf.export_glb(mesh.scene(), tree_postprocessor=unlit))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--engine', required=True, type=Path, help='PlayCanvas 2.24.3 playcanvas.min.mjs')
    parser.add_argument('--cli', required=True, type=Path, help='SplatTransform 3.12.0 cli.mjs')
    parser.add_argument('--node', default='node')
    parser.add_argument('--gaussians', type=int, default=500_000)
    parser.add_argument('--preview-gaussians', type=int, default=140_000)
    args = parser.parse_args()
    if not 1 <= args.preview_gaussians < args.gaussians:
        parser.error('--preview-gaussians must be smaller than --gaussians')
    config = json.loads(args.config.read_bytes())
    source = Path(config['scene_usd']).with_suffix('.ply')
    args.output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.output) as temporary:
        root = Path(temporary)
        preview = root / 'preview.ply'
        command = [args.node, str(args.cli)]
        subprocess.run([*command, str(source), '-H', '0', '--decimate', str(args.gaussians), str(preview)], check=True)
        subprocess.run([*command, str(preview), str(root / 'site.sog')], check=True)
        coarse = root / 'coarse.ply'
        subprocess.run([*command, str(preview), '--decimate', str(args.preview_gaussians), str(coarse)], check=True)
        subprocess.run([*command, str(coarse), str(root / 'coarse.sog')], check=True)
        shutil.copyfile(args.engine, root / 'engine.mjs')
        (root / 'engine.mjs.gz').write_bytes(gzip.compress(args.engine.read_bytes(), mtime=0))
        license_file = args.engine.parent.parent / 'LICENSE'
        if license_file.is_file():
            shutil.copyfile(license_file, root / 'playcanvas-license.txt')
        export_terrain(config, root / 'terrain.glb')
        assets = ('site.sog', 'coarse.sog', 'terrain.glb', 'engine.mjs')
        hashes = {name: hashlib.sha256((root / name).read_bytes()).hexdigest() for name in assets}
        manifest = {
            'scene': config['scene_id'],
            'scale': config['scene_scale'],
            'translation': config['scene_translation'],
            'orientation': config['scene_orientation'],
            'crop_min': config.get('scene_crop_min'),
            'crop_max': config.get('scene_crop_max'),
            'gaussians': args.gaussians,
            'preview_gaussians': args.preview_gaussians,
            'assets': hashes,
        }
        (root / 'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
        for name in (*assets, 'engine.mjs.gz', 'playcanvas-license.txt', 'manifest.json'):
            if (root / name).is_file():
                (root / name).replace(args.output / name)


if __name__ == '__main__':
    main()
