"""Prepare a vision-inspected physical lane in an accepted scene index."""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from closed_loop_v8.cooperation_adapter import direct_segment_supported
from closed_loop_v8.maintenance_site import factory_site
from closed_loop_v8.scene_automation import SurfaceMap


def configure_paired_patrol(scene, nav, scout, station):
    exploration = scene['cooperation']['exploration']
    pairs = []
    starts = scene['starts']
    for ground in (actor for actor in sorted(starts) if actor.startswith('G')):
        suffix = ground[1:]
        air = 'U'+suffix
        start = np.asarray(starts[ground][:2])
        yaw = scene.get('robot_start_yaws', {}).get(ground, 0.)
        if ground == scout:
            yaw = -math.pi/2
        lengths = (2.25, 1.85) if ground == scout else (9., 7.5, 6., 4.5, 3.)
        point = None
        for distance in lengths:
            for turn in (0., .25, -.25, .5, -.5, .8, -.8, 1.2, -1.2, 1.57, -1.57, 2.2, -2.2, math.pi):
                heading = yaw+turn
                candidate = start + distance*np.array([math.cos(heading),math.sin(heading)])
                if ground==scout and candidate[1] > start[1]+.5:
                    continue
                if direct_segment_supported(nav,start,candidate,maximum=distance+.01):
                    point = candidate
                    break
            if point is not None:
                break
        if point is None:
            raise ValueError(f'{ground} has no supported paired patrol route')
        if ground == scout:
            nav.plan(point, station, kind='ground')
        # The drone scans the same XY point, at its existing calibrated cruise altitude.
        air_start = start - 15.*np.array([math.cos(heading),math.sin(heading)])
        starts[air][:2] = air_start.tolist()
        pair = dict(id='P'+suffix,ground=ground,air=air,ground_sector='G-P'+suffix,air_sector='U-P'+suffix)
        pairs.append(pair)
        for kind, key in (('ground','ground_sector'),('aerial','air_sector')):
            exploration['sectors'].append(dict(id=pair[key],kind=kind,position=point.tolist(),patrol_pair=pair['id']))
    exploration.update(patrol_pairs=pairs,reserved_scout=scout)
    scene['vision_maintenance']['patrol_required'] = True
    scene['cooperation']['director'].update(overview_seconds=5.,scout_cycle_seconds=4.,
                                            scout_actors=['G1','G2','G3','G4','G5'])
    scene['scene_label'] = 'scene_002 · 空地联合巡检与视觉清障'
    scene['mission'] = ('五组无人机和地面车联合巡检。无人机先到本组区域并向地面车回报，地面车确认后回传。'
                        '五组完成后由 G4 复查通道。若视觉模型识别到异常，由 H1 到场测距，Franka 搬移同一物体，再复拍。')


def prepare(source, output, clear_lane=False, paired_patrol=False, air_ground=False, fixture_seed=None):
    source = Path(source)
    index = json.loads(source.read_text(encoding='utf-8'))
    original = Path(index['scene_config'])
    scene = json.loads(original.read_text(encoding='utf-8'))
    nav = SurfaceMap.load(scene['navigation_map'])
    if scene.get('scene_id') == 'scene_001':
        configure_wide_patrol(scene, nav, clear_lane, air_ground, fixture_seed)
        return write_index(index, original, scene, output)
    if air_ground or fixture_seed is not None:
        raise ValueError('the controlled comparison is configured for scene_001')
    origin, _ = factory_site(scene)
    scout = 'G4'
    start = (origin + [.36,-2.70,0.])[:2]
    station = (origin + [.36,-1.83,0.])[:2]
    if any(not nav.is_safe(p) or not nav.body_is_clear(p) for p in (start,station)):
        raise ValueError('scout approach is outside supported road')
    nav.plan(start,station,kind='ground')
    scene['starts'][scout] = [*start.tolist(), nav.z(start,reference=True)+.250943615]
    scene.setdefault('robot_start_yaws', {})[scout] = math.pi/2
    scene.update(dynamic_boxes=[], scene_label='scene_002 · 视觉巡检与同物体清障',
                 mission='五车五机巡检厂区。G4 到指定观察位用相机检查通道是否占道。若模型识别到障碍，'
                         '以测距确认位置，交 H1 到场复核、Franka 搬移同一物体，再复拍复扫确认通行。',
                 vision_maintenance={'scout':scout,'station_xy':station.tolist(),'test_obstruction':not clear_lane},
                 mission_seconds=180., wall_time_budget_seconds=720.)
    if paired_patrol:
        configure_paired_patrol(scene, nav, scout, station)
    return write_index(index, original, scene, output)


def configure_wide_patrol(scene, nav, clear_lane, air_ground=False, fixture_seed=None):
    cooperation = scene['cooperation']
    exploration = cooperation['exploration']
    if not cooperation.get('patrol_only') or len(exploration.get('patrol_pairs', [])) != 5:
        raise ValueError('scene_001 vision requires the full core patrol configuration')
    scout = 'G2'
    worksite = np.array([130.4, -18.8])
    station = (worksite + [.36,-1.83]).tolist()
    pair = next(row for row in exploration['patrol_pairs'] if row['ground'] == scout)
    paired_point = next(row['position'] for row in exploration['sectors']
                        if row['id'] == pair['ground_sector'])
    nav.plan(paired_point, station, actor=scout)
    exploration.update(reserved_scout=scout, scout_patrol_visits=3)
    scene.update(
        vision_maintenance=dict(scout=scout, station_xy=station, worksite_xy=worksite.tolist(),
                                patrol_required=True, test_obstruction=not clear_lane),
        scene_label='scene_001 · 空地全域巡检与视觉清障',
        mission=('五组空地机器人互相回报并分区巡检。G2 完成配对复核和分区巡检后，用原生相机检查东侧通道。'
                 '若视觉模型识别出异常，H1 到场复检，Franka 搬移同一物体，复拍确认后继续巡检。'),
    )
    if fixture_seed is not None:
        scene['vision_maintenance']['fixture_seed'] = fixture_seed
        exploration['observation_coverage'] = True
    if air_ground:
        scene['vision_maintenance']['air_scout'] = pair['air']
        exploration['observation_coverage'] = True
        scene['scene_label'] = 'scene_001 · 空地互补巡检与协作取证'
        scene['mission'] = ('五组空地机器人分区巡检。U2 从空中扫描东侧通道并回报疑似异常，G2 用近景相机和测距复核。'
                            '确认占道后由 H1 到场复检，Franka 搬移同一物体，复验后继续巡检。')
    factory_site(scene)


def write_index(index, original, scene, output):
    output = Path(output).resolve()
    output.mkdir(parents=True,exist_ok=False)
    config = output/'scene_config.json'
    config.write_text(json.dumps(scene,ensure_ascii=False,indent=2),encoding='utf-8')
    artifacts = dict(index['artifact_sha256'])
    artifacts.pop(str(original), None)
    artifacts[str(config)] = hashlib.sha256(config.read_bytes()).hexdigest()
    index.update(scene_config=str(config),artifact_sha256=artifacts)
    result = output/'scene_index.json'
    result.write_text(json.dumps(index,ensure_ascii=False,indent=2),encoding='utf-8')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--clear-lane', action='store_true')
    parser.add_argument('--paired-patrol', action='store_true')
    parser.add_argument('--air-ground', action='store_true')
    parser.add_argument('--fixture-seed', type=int)
    args = parser.parse_args()
    print(prepare(args.source,args.output,args.clear_lane,args.paired_patrol,args.air_ground,args.fixture_seed))
