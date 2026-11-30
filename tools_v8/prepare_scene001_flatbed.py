"""Fit an independently identified scene_001 flatbed collider to paired reconstruction views."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from closed_loop_v8.geometry import quaternion_matrix
from tools_v8.prepare_vision_lane import write_index


OBJECT = 'EastFlatbed'
REGIONS = {
    'Cab': [(677, 612), (710, 590), (743, 634), (710, 655)],
    'Bed': [(709, 651), (739, 634), (778, 694), (752, 715)],
    'GroundReference': [(630, 620), (656, 606), (720, 717), (699, 732)],
}
VIEW_OFFSETS = {0: 0, 2: 94}


def digest(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def read_region_points(ply, scene, capture):
    views = capture['views']
    scale = scene['scene_scale']
    intrinsics = np.asarray(capture['intrinsics'])
    with ply.open('rb') as stream:
        if stream.readline().strip() != b'ply':
            raise ValueError('expected binary Gaussian PLY')
        if stream.readline().strip() != b'format binary_little_endian 1.0':
            raise ValueError('unsupported PLY format')
        fields, count = [], None
        for _ in range(1000):
            words = stream.readline().decode('ascii').split()
            if words[:2] == ['element', 'vertex']:
                count = int(words[2])
            elif words[:1] == ['property']:
                if words[1] != 'float':
                    raise ValueError('expected float Gaussian vertex fields')
                fields.append((words[2], '<f4'))
            elif words == ['end_header']:
                break
        else:
            raise ValueError('missing PLY header terminator')
        offset = stream.tell()
    raw = np.memmap(ply, dtype=fields, mode='r', offset=offset, shape=(count,))
    xyz = np.column_stack([raw[key] for key in ('x', 'y', 'z')])
    rotation = quaternion_matrix(scene['scene_orientation'])
    xyz = xyz @ rotation.T * scale + scene['scene_translation']
    lower, upper = [132, -63, -12], [160, -36, 12]
    xyz = xyz[np.all((xyz >= lower) & (xyz <= upper), axis=1)]

    pixels = {}
    for i in VIEW_OFFSETS:
        view = views[i]
        local = (xyz / scale - view['eye']) @ np.asarray(view['rotation'])
        u = intrinsics[0, 2] - intrinsics[0, 0] * local[:, 0] / local[:, 2]
        v = intrinsics[1, 2] + intrinsics[1, 1] * local[:, 1] / local[:, 2]
        pixels[i] = np.rint(np.column_stack([u, v])).astype(int)
    results = {}
    for name, polygon in REGIONS.items():
        keep = np.ones(len(xyz), dtype=bool)
        for i, shift in VIEW_OFFSETS.items():
            mask = Image.new('1', (1024, 768))
            ImageDraw.Draw(mask).polygon([(u, v+shift) for u, v in polygon], fill=1)
            u, v = pixels[i].T
            valid = (u >= 0) & (u < 1024) & (v >= 0) & (v < 768)
            keep &= valid & np.asarray(mask)[np.clip(v, 0, 767), np.clip(u, 0, 1023)]
        results[name] = xyz[keep]
    if any(len(points) < 30 for points in results.values()):
        raise ValueError('insufficient shared observation support for the flatbed')
    return results


def fit(regions):
    front = np.median(regions['Cab'], axis=0)
    rear = np.median(regions['Bed'], axis=0)
    direction = rear[:2] - front[:2]
    direction /= np.linalg.norm(direction)
    lateral = np.array([-direction[1], direction[0]])
    basis = np.column_stack([direction, lateral])
    origin = (front + rear) / 2
    origin[2] = np.quantile(regions['GroundReference'][:, 2], .35)
    yaw = np.degrees(np.arctan2(direction[1], direction[0]))
    boxes = {}
    for name in ('Cab', 'Bed'):
        points = regions[name] - origin
        uv = points[:, :2] @ basis
        lower = np.quantile(uv, .08, axis=0)
        upper = np.quantile(uv, .92, axis=0)
        height = float(np.quantile(points[:, 2], .8))
        local_xy = (lower + upper) / 2
        boxes[name] = dict(center_local=[*local_xy, height/2],
                           size=[*(upper-lower), height],
                           center_world=[*(origin[:2] + basis @ local_xy), origin[2] + height/2])
    return origin.tolist(), float(yaw), boxes


def write_usd(path, origin, yaw, boxes):
    def triple(values):
        return '(' + ', '.join(f'{x:.8f}' for x in values) + ')'

    pieces = []
    for name, box in boxes.items():
        pieces.append(f'''
    def Cube "{name}" (
        prepend apiSchemas = ["PhysicsCollisionAPI"]
    )
    {{
        double size = 1
        double3 xformOp:translate = {triple(box['center_local'])}
        float3 xformOp:scale = {triple(box['size'])}
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    }}
''')
    path.write_text(f'''#usda 1.0
(
    defaultPrim = "{OBJECT}"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "{OBJECT}"
{{
    custom string sourceObjectId = "scene001_east_flatbed"
    double3 xformOp:translate = {triple(origin)}
    float xformOp:rotateZ = {yaw:.8f}
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateZ"]
{''.join(pieces)}}}
''', encoding='utf-8')


def prepare(source, ply, capture_path, output):
    source = Path(source)
    ply = Path(ply).resolve()
    capture_path = Path(capture_path).resolve()
    index = json.loads(source.read_text(encoding='utf-8'))
    original = Path(index['scene_config'])
    scene = json.loads(original.read_text(encoding='utf-8'))
    capture = json.loads(capture_path.read_text(encoding='utf-8'))
    if (scene['scene_id'] != 'scene_001'
            or capture['source_ply_sha256'] != index['source_ply_sha256']
            or capture['tile_id'] != '+002_-001'
            or ply.stem != Path(scene['scene_usd']).stem):
        raise ValueError('unexpected reconstruction provenance for the east flatbed')
    points = read_region_points(ply, scene, capture)
    origin, yaw, boxes = fit(points)
    output = Path(output).resolve()
    asset = output / 'east_flatbed.usda'
    item = dict(usd=str(asset), mode='static', pose_world=origin, yaw_deg=yaw, boxes=boxes,
                metric_calibrated=False, fit='two_view_masks_and_gaussian_centers',
                source_ply_sha256=index['source_ply_sha256'], filtered_ply_sha256=digest(ply),
                registered_view_manifest_sha256=digest(capture_path),
                source_views=[dict(
                    image=capture['views'][i]['image'],
                    sha256=digest(capture_path.parent/capture['views'][i]['image']),
                    offset_y=shift,
                ) for i, shift in VIEW_OFFSETS.items()],
                polygons_view_0=REGIONS,
                shared_point_count={key:len(value) for key,value in points.items()})
    scene.update(scene_label='scene_001 · 原场景平板车碰撞验证',
                 mission='沿现有空地分区巡检路线运行，东侧原场景平板车具备静态碰撞与测距响应。')
    write_index(index, original, scene, output)
    write_usd(asset, origin, yaw, boxes)
    item['sha256'] = digest(asset)
    scene['source_object_colliders'] = {OBJECT:item}
    config_path = output/'scene_config.json'
    config_path.write_text(json.dumps(scene, ensure_ascii=False, indent=2), encoding='utf-8')
    index['artifact_sha256'].update({str(asset):item['sha256'], str(config_path):digest(config_path)})
    result = output/'scene_index.json'
    result.write_text(json.dumps(index, ensure_ascii=False, indent=2), encoding='utf-8')
    (output/'flatbed_provenance.json').write_text(json.dumps(item, indent=2)+'\n', encoding='utf-8')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True)
    parser.add_argument('--ply', required=True)
    parser.add_argument('--capture', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    print(prepare(args.source, args.ply, args.capture, args.output))
