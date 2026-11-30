"""Bake collision shells for the supported visible surface of scene_001."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from closed_loop_v8.geometry import quaternion_matrix
from tools_v8.prepare_scene001_flatbed import digest
from tools_v8.prepare_vision_lane import write_index


PITCH = .65
MIN_POINTS = 3
FACE_OFFSETS = (
    ((-1,0,0), ((0,0,0),(0,0,1),(0,1,1),(0,1,0))),
    ((1,0,0), ((1,0,0),(1,1,0),(1,1,1),(1,0,1))),
    ((0,-1,0), ((0,0,0),(1,0,0),(1,0,1),(0,0,1))),
    ((0,1,0), ((0,1,0),(0,1,1),(1,1,1),(1,1,0))),
    ((0,0,-1), ((0,0,0),(0,1,0),(1,1,0),(1,0,0))),
    ((0,0,1), ((0,0,1),(1,0,1),(1,1,1),(0,1,1))),
)


def visible_centers(path, scene):
    with path.open('rb') as stream:
        if stream.readline().strip() != b'ply' or stream.readline().strip() != b'format binary_little_endian 1.0':
            raise ValueError('expected a binary Gaussian PLY')
        fields, count = [], None
        for _ in range(1000):
            words = stream.readline().decode('ascii').split()
            if words[:2] == ['element', 'vertex']:
                count = int(words[2])
            elif words[:1] == ['property']:
                if words[1] != 'float':
                    raise ValueError('expected float Gaussian properties')
                fields.append((words[2], '<f4'))
            elif words == ['end_header']:
                break
        else:
            raise ValueError('unterminated Gaussian PLY header')
        offset = stream.tell()
    data = np.memmap(path, dtype=fields, mode='r', offset=offset, shape=(count,))
    rotation = quaternion_matrix(scene['scene_orientation'])
    scale = scene['scene_scale']
    west, east, south, north = scene['bounds']
    pieces = []
    for i in range(0, count, 100000):
        chunk = data[i:i+100000]
        size = np.maximum.reduce([chunk[f'scale_{k}'] for k in range(3)])
        # Opacity >= .10 and maximum principal sigma <= 1.25 scene meters.
        filtered = chunk[(chunk['opacity'] >= np.log(.1/.9)) & (size <= np.log(1.25/scale))]
        xyz = np.column_stack([filtered[key] for key in ('x','y','z')])
        xyz = xyz @ rotation.T * scale + scene['scene_translation']
        bounded = ((xyz[:, 0] >= west) & (xyz[:, 0] <= east) &
                   (xyz[:, 1] >= south) & (xyz[:, 1] <= north))
        pieces.append(xyz[bounded & np.isfinite(xyz).all(axis=1)])
    return count, np.concatenate(pieces)


def protected_cells(cells, scene):
    centers = (cells + .5) * PITCH
    with np.load(scene['terrain_npz'], allow_pickle=False) as mesh:
        road = mesh['vertices']
    distance, index = cKDTree(road[:, :2]).query(centers[:, :2], workers=4)
    ground = road[index, 2]
    half = PITCH/2
    clearance = ((distance <= .45 + PITCH/np.sqrt(2)) &
                 (centers[:, 2]+half >= ground-.25) & (centers[:, 2]-half <= ground+.95))
    authored = np.zeros(len(cells), dtype=bool)
    for asset in scene.get('source_object_colliders', {}).values():
        radians = np.radians(asset['yaw_deg'])
        cosine, sine = np.cos(radians), np.sin(radians)
        rotation = np.array([[cosine,-sine,0.],[sine,cosine,0.],[0.,0.,1.]])
        local = (centers - asset['pose_world']) @ rotation
        for box in asset['boxes'].values():
            authored |= np.all(np.abs(local - box['center_local']) <= np.array(box['size'])/2 + PITCH, axis=1)
    return clearance, authored


def surface_mesh(cells):
    minimum = cells.min(axis=0)-1
    shape = tuple(cells.max(axis=0)-minimum+2)
    relative = cells-minimum
    keys = np.ravel_multi_index(relative.T, shape)
    face_quads, adjacent_from, adjacent_to = [], [], []
    for neighbor, offsets in FACE_OFFSETS:
        adjacent = np.ravel_multi_index((relative+neighbor).T, shape)
        positions = np.searchsorted(keys, adjacent).clip(max=len(keys)-1)
        occupied = keys[positions] == adjacent
        face_quads.append(cells[~occupied, None, :] + np.asarray(offsets)[None, :, :])
        adjacent_from.append(np.flatnonzero(occupied))
        adjacent_to.append(positions[occupied])
    quads = np.concatenate(face_quads)
    vertices, inverse = np.unique(quads.reshape(-1,3), axis=0, return_inverse=True)
    quads = inverse.reshape(-1,4)
    faces = np.concatenate([quads[:, (0,1,2)],quads[:, (0,2,3)]]).astype(np.int32)
    rows, columns = np.concatenate(adjacent_from), np.concatenate(adjacent_to)
    edges = coo_matrix((np.ones(len(rows),np.uint8),(rows,columns)), shape=(len(keys),len(keys)))
    components, labels = connected_components(edges, directed=False)
    return (vertices*PITCH).astype(np.float32), faces, components, labels


def survey(cells, counts, labels):
    # Choose exposed targets across the scene. Check the uppermost surface in
    # each selected XY column so a downwards physics query has one answer.
    columns = {}
    for i, (x,y,_) in enumerate(cells):
        columns[(int(x),int(y))] = i
    regions = {}
    for i in columns.values():
        xyz = (cells[i]+.5)*PITCH
        key = tuple(np.floor(xyz[:2]/30).astype(int))
        if key not in regions or counts[i] > counts[regions[key]]:
            regions[key] = i
    return [dict(position_xy=((cells[i,:2]+.5)*PITCH).tolist(),
                 surface_top=float((cells[i,2]+1)*PITCH),
                 point_support=int(counts[i]), component=int(labels[i]))
            for _,i in sorted(regions.items())]


def prepare(source, ply, output):
    index = json.loads(Path(source).read_text(encoding='utf-8'))
    original = Path(index['scene_config'])
    scene = json.loads(original.read_text(encoding='utf-8'))
    ply = Path(ply).resolve()
    if scene['scene_id'] != 'scene_001' or ply.with_suffix('.usdz') != Path(scene['scene_usd']):
        raise ValueError('expected the PLY used by the current 001 rendering asset')
    total, xyz = visible_centers(ply,scene)
    cells, support = np.unique(np.floor(xyz/PITCH).astype(np.int32), axis=0, return_counts=True)
    enough = support >= MIN_POINTS
    supported_cells, supported_counts = cells[enough], support[enough]
    road, authored = protected_cells(supported_cells, scene)
    keep = ~(road | authored)
    cells, counts = supported_cells[keep], supported_counts[keep]
    if not len(cells):
        raise ValueError('no supported collision geometry')
    vertices, faces, components, labels = surface_mesh(cells)
    bounds = scene['bounds']
    occupied_columns = len(np.unique(cells[:,:2],axis=0))
    report = dict(source_ply_sha256=index['source_ply_sha256'], filtered_ply_sha256=digest(ply),
                  input_gaussians=total, filtered_point_support=len(xyz), minimum_points_per_cell=MIN_POINTS,
                  grid_pitch_scene_m=PITCH, supported_voxels=len(supported_cells),
                  road_clearance_excluded_voxels=int(road.sum()),
                  authored_object_excluded_voxels=int((authored & ~road).sum()),
                  voxel_count=len(cells), supporting_gaussians=int(counts.sum()),
                  connected_regions=components, collision_vertices=len(vertices), collision_triangles=len(faces),
                  occupied_xy_cells=occupied_columns, occupied_xy_m2=round(occupied_columns*PITCH**2,2),
                  bounds_world=bounds, absolute_scale_calibrated=False,
                  surveyed_columns=survey(cells,counts,labels))
    output = Path(output).resolve()
    mesh = output/'static_obstacle_shell.npz'
    audit = output/'collision_coverage.json'
    scene.update(obstacle_mesh_npz=str(mesh), collision_coverage_report=str(audit),
                 scene_label='scene_001 · 全场静态碰撞覆盖',
                 mission='沿现有空地分区巡检路线运行。场景可见且证据充分的静态表面参与碰撞和测距。')
    result = write_index(index, original, scene, output)
    np.savez_compressed(mesh, vertices=vertices, faces=faces)
    audit.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    index['artifact_sha256'].update({str(mesh):digest(mesh),str(audit):digest(audit)})
    result.write_text(json.dumps(index,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',required=True)
    parser.add_argument('--ply',required=True)
    parser.add_argument('--output',required=True)
    args = parser.parse_args()
    print(prepare(args.source,args.ply,args.output))
