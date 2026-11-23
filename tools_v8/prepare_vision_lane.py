"""Prepare a vision-inspected physical lane in the accepted scene_002 index."""
import argparse
import hashlib
import json
import math
from pathlib import Path

from closed_loop_v8.maintenance_site import factory_site
from closed_loop_v8.scene_automation import SurfaceMap


def prepare(source, output, clear_lane=False):
    source = Path(source)
    index = json.loads(source.read_text(encoding='utf-8'))
    original = Path(index['scene_config'])
    scene = json.loads(original.read_text(encoding='utf-8'))
    nav = SurfaceMap.load(scene['navigation_map'])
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
    args = parser.parse_args()
    print(prepare(args.source,args.output,args.clear_lane))
