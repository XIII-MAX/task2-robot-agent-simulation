"""Build a pinned scene_001 interaction pilot from the deployed patrol profile."""

import argparse
import hashlib
import json
from pathlib import Path

from closed_loop_v8.maintenance import DROP
from closed_loop_v8.maintenance_site import factory_site
from tools_v8.prepare_vision_lane import write_index


ASSET = Path(__file__).resolve().parent / 'assets' / 'scene001_parts_box.usda'
DIMENSIONS = (.09, .065, .03)


def prepare(source, output, offset, clear_lane, *, gpu=None):
    index = json.loads(Path(source).read_text(encoding='utf-8'))
    original = Path(index['scene_config'])
    scene = json.loads(original.read_text(encoding='utf-8'))
    vision = scene.get('vision_maintenance', {})
    if scene.get('scene_id') != 'scene_001' or not vision.get('air_scout'):
        raise ValueError('pilot requires the 001 air-ground patrol profile')
    if not -.08 <= offset <= .08:
        raise ValueError('placement exceeds the audited worksite envelope')
    origin, _ = factory_site(scene)
    vision.update(
        test_obstruction=not clear_lane,
        interaction_asset={
            'id': 'parts_box_001',
            'label': '零件周转盒',
            'usd': str(ASSET),
            'sha256': hashlib.sha256(ASSET.read_bytes()).hexdigest(),
            'dimensions_m': DIMENSIONS,
            'nominal_mass_kg': .024,
            'geometry_provenance': 'parametric_model_from_published_product_dimensions',
            'dimensions_reference': 'https://reallyusefulproducts.co.uk/germany/html/boxdetails.php',
            'physics_provenance': 'simulated_contact_parameters',
            'spawn_offset_x_m': offset,
            'recovery_xy_m': (origin[:2] + DROP[:2]).tolist(),
        },
    )
    scene.update(
        scene_label='scene_001 · 零件周转盒清障试点',
        mission=('空地分区巡检，检查东侧通道是否畅通。U2 从空中发现疑似占道物，'
                 'G2 用近景相机和测距复核，H1 到场确认，Franka 将同一物体搬到回收区。'
                 '物体稳定后复扫通道，确认可通行再恢复巡检。'),
    )
    if gpu is not None:
        scene['active_gpu'] = gpu
    index['artifact_sha256'][str(ASSET)] = vision['interaction_asset']['sha256']
    return write_index(index, original, scene, output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--offset', type=float, default=0.)
    parser.add_argument('--clear-lane', action='store_true')
    parser.add_argument('--gpu', type=int)
    args = parser.parse_args()
    print(prepare(args.source, args.output, args.offset, args.clear_lane, gpu=args.gpu))


if __name__ == '__main__':
    main()
