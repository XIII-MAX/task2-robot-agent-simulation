"""Assign an audited full-scene atlas to paired and continuous search."""

import argparse
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np
from scipy import ndimage

from closed_loop_v8.acceptance import validate_mission_assets
from closed_loop_v8.clear_core import core_bounds, core_sectors, quality_tiles
from closed_loop_v8.coverage import connected_territories, coverage_route
from closed_loop_v8.scene_automation import SurfaceMap


def digest(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def prepare(config, full_index, output):
    config, out = Path(config).resolve(), Path(output).resolve()
    scene = json.loads(config.read_text())
    validate_mission_assets(scene)
    with np.load(scene['navigation_map'], allow_pickle=False) as archive:
        data = {key: archive[key] for key in archive.files}
    origin, step = data['origin'], float(data['step'])
    nav = SurfaceMap.load(scene['navigation_map'])
    ground = {a: p for a, p in scene['starts'].items() if a.startswith('G')}
    air_ids = {a for a in scene['starts'] if a.startswith('U')}
    if len(ground) != 5 or air_ids != {'U' + a[1:] for a in ground}:
        raise ValueError('atlas must contain five matched ground and aerial spawns')
    # Cruise above the entire retained Gaussian bound and every collision proxy.
    envelope = scene['gaussian_activity_exclusion']
    ceiling = max(float(np.nanmax(nav.surface_top)),
                  envelope['height_envelope_m'][1] + 3 * envelope['maximum_sigma_m'])
    flight_z = ceiling + 65.
    tiles, threshold = quality_tiles(json.loads(Path(full_index).read_text()), scene['scene_scale'])
    visual_bounds = core_bounds(tiles)
    corners = [[x, y] for tile in tiles for x in tile['bounds'][:2] for y in tile['bounds'][2:]]
    ground_corners = [[p[0] + dx, p[1] + dy] for p in ground.values()
                      for dx in (-6., 6.) for dy in (-6., 6.)]
    flight_points = np.asarray(corners + ground_corners)
    before = np.maximum(0, np.ceil((origin - flight_points.min(axis=0) + 2.) / step)).astype(int)
    last = origin + (np.array(nav.safe.shape) - 1) * step
    after = np.maximum(0, np.ceil((flight_points.max(axis=0) + 2. - last) / step)).astype(int)
    pads = tuple(zip(before, after))
    for key, grid in data.items():
        if grid.shape == nav.safe.shape:
            data[key] = np.pad(grid, pads) if grid.dtype == bool else np.pad(grid, pads, mode='edge')
    origin = data['origin'] = origin - before * step
    nav = SurfaceMap(data['height'], data['safe'], origin, step, reference=data['reference'],
                     body_clear_safe=data['body_clear_safe'])
    areas, assigned = connected_territories(nav.safe & nav.body_clear_safe, ground, origin, step)
    ground_cells = np.argwhere(assigned)
    ground_bounds = [(origin + limit * step).tolist() for limit in
                     (ground_cells.min(axis=0), ground_cells.max(axis=0))]
    flight_limits = np.rint((flight_points - origin) / step).astype(np.int32)
    hull = cv2.convexHull(flight_limits[:, ::-1])
    plane = np.zeros(nav.safe.shape, dtype=np.uint8)
    cv2.fillConvexPoly(plane, hull, 1)
    plane = ndimage.distance_transform_edt(np.pad(plane, 1))[1:-1, 1:-1] * step >= 1.
    top = np.full(nav.safe.shape, ceiling, dtype=np.float32)

    pairs, sectors, starts, first = [], [], {}, {}
    routes, proofs = {}, {}
    for index, (actor, spawn) in enumerate(sorted(ground.items())):
        suffix = actor[1:]
        drone = 'U' + suffix
        launches = origin + np.argwhere(areas[actor] & plane) * step
        deltas = launches - spawn[:2]
        distances = np.linalg.norm(deltas, axis=1)
        local = launches[(distances >= 2.) & (distances <= 5.)]
        if not len(local):
            raise ValueError(f'{actor} has no supported shared air-ground checkpoint near its launch')
        # Favor a direct first leg through the assigned connected ground support.
        local_nav = SurfaceMap(nav.height, areas[actor], origin, step)
        pick = min(local, key=lambda point: abs(math.dist(spawn[:2], point) - 2.4))
        local_nav.plan(spawn, pick)
        altitude = flight_z + 1.3 * index
        starts[actor] = [*spawn[:2], nav.z(spawn[:2]) + .250943615]
        if not plane[nav.cell(spawn[:2])]:
            raise ValueError(f'{drone} launch lies outside the safe cruise plane')
        starts[drone] = [*spawn[:2], altitude]
        first[actor] = pick.tolist()
        first[drone] = [*pick.tolist(), altitude]
        pair = dict(id='P' + suffix, ground=actor, air=drone,
                    ground_sector='G-P' + suffix, air_sector='U-P' + suffix)
        pairs.append(pair)
        for member, kind, key in ((actor, 'ground', 'ground_sector'), (drone, 'aerial', 'air_sector')):
            sectors.append(dict(id=pair[key], kind=kind, position=first[member][:2],
                                patrol_pair=pair['id'], eligible_actors=[member]))
        candidates, proofs[actor] = coverage_route(areas[actor], spawn, origin, step, 3.5)
        routes[actor] = [point for point in candidates if math.dist(point, pick) >= .1]
        if not routes[actor]:
            raise ValueError(f'{actor} lacks a follow-on ground sector')
        for number, point in enumerate(routes[actor], 1):
            sectors.append(dict(id=f'G-{suffix}-{number:03}', kind='ground', position=point,
                                eligible_actors=[actor]))

    # Sector pitch is derived from the camera's smaller projected field of view.
    focal = 15.
    margin = .65
    radius = (flight_z - ceiling) * (20.955 / (2 * focal * (16 / 9))) * margin
    air_nav = SurfaceMap(nav.height, assigned, origin, step, aerial_safe=plane, surface_top=top)
    flight_sectors = core_sectors(tiles, air_nav, radius * math.sqrt(2), flight_z)
    if len(flight_sectors) < 5:
        raise ValueError('insufficient surveyed air sectors')
    sectors.extend(flight_sectors)

    out.mkdir(parents=True, exist_ok=False)
    navigation = out / 'navigation_map.npz'
    data.update(safe=assigned, aerial_safe=plane, surface_top=top, interpolate_ground=True, smooth_routes=True)
    data.update({'patrol_mask_' + actor: mask for actor, mask in areas.items()})
    np.savez_compressed(navigation, **data)
    x0,x1,y0,y1 = visual_bounds
    center = [(x0+x1)/2, (y0+y1)/2]
    ground_z = float(np.median([p[2] for p in ground.values()]))
    eye = [center[0], center[1]-(y1-y0)*.16, ground_z+max(x1-x0,(y1-y0)*1.45)]
    aim = [*center, ground_z]
    view = dict(search_eye=eye, search_target=aim,
                overview_seconds=5., scout_cycle_seconds=6., patrol_pair_altitude=24.)
    scene.pop('sector_routes', None)
    scene.update(navigation_map=str(navigation), starts=starts, sectors=first,
                 patrol_routes={a: [p] for a, p in first.items()}, dynamic_boxes=[],
                 object_position=[0., 0., -1000.], follow_camera_agents=[],
                 scene_label=f"{scene['scene_id']} · 全场空地协同巡检",
                 scene_scale_note='尺度为同场景车辆先验估计，地面巡检限于已验证连通区域。',
                 mission='五组空地机器人先在本组分区回报和复核，再认领可达巡检分区，优先覆盖未访问区域并循环巡检。',
                 camera_eye=eye, camera_target=aim, bounds=visual_bounds,
                 preserve_configured_camera=True, record_stride=15, mission_seconds=600.,
                 ground_cruise_speed=.50, aerial_speed=2.2,
                 wheel_acceleration_limit_rad_s2=4., ground_solver_position_iterations=32,
                 ground_solver_velocity_iterations=8, ground_motor_torque_limit_nm=40.,
                 aerial_camera_nadir=True, aerial_camera_focal_mm=focal, sensor_far_clip=5000.,
                 enforce_aerial_footprint=True, aerial_flight_band=[flight_z-.45, flight_z+6.],
                 altitude_range=[flight_z-scene['ground_reference_z']-.5, flight_z-scene['ground_reference_z']+7.],
                 cooperation=dict(patrol_only=True, neighbor_radius=25., max_model_decisions=800,
                                  director=view, exploration=dict(sectors=sectors, patrol_pairs=pairs,
                                  arrival_tolerance=.65, lease_seconds=55., search_focal_mm=focal,
                                  mission_bounds=visual_bounds,
                                  ground_bounds=ground_bounds, supported_ground_area=float(assigned.sum()*step**2),
                                  clear_core=dict(tiles=tiles, ground_bounds=ground_bounds,
                                                  quality_minimum_sample_count=threshold))))
    cfg = out / 'scene_config.json'
    cfg.write_text(json.dumps(scene, ensure_ascii=False, indent=2), encoding='utf-8')
    assets = [cfg, navigation, *(Path(scene[key]) for key in
              ('scene_usd','terrain_npz','terrain_texture','obstacle_mesh_npz','road_proxy_report') if scene.get(key))]
    report = dict(scene_id=scene['scene_id'], scene_config=str(cfg), source_atlas=str(config),
                  source_ply_sha256=scene['source_ply_sha256'],
                  supported_ground_cells=int(nav.safe.sum()), assigned_ground_cells=int(assigned.sum()),
                  cleared_flight_cells=int(plane.sum()), aerial_nominal_radius=radius,
                  ground_sector_count=sum(s['kind']=='ground' for s in sectors),
                  aerial_sector_count=sum(s['kind']=='aerial' for s in sectors),
                  planned_footprints=proofs, physical_robot_count=len(starts),
                  artifact_sha256={str(path): digest(path) for path in assets})
    (out / 'scene_index.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps({k:v for k,v in report.items() if k not in ('artifact_sha256','planned_footprints')}), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    parser.add_argument('--full-index', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    prepare(args.config, args.full_index, args.output)
