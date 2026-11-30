"""Exercise the fitted flatbed with native PhysX rays and a gravity-driven probe."""

import argparse
import json
import math
import os
from pathlib import Path
import traceback


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--gpu', type=int, default=1)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    scenario = json.loads(args.scene.read_text(encoding='utf-8'))
    specification = scenario['source_object_colliders']['EastFlatbed']

    os.environ.setdefault('ACCEPT_EULA', 'Y')
    os.environ.setdefault('OMNI_KIT_ACCEPT_EULA', 'YES')
    from isaacsim import SimulationApp
    app = SimulationApp(dict(headless=True, multi_gpu=False, active_gpu=args.gpu,
                             width=960, height=720))
    try:
        import omni.usd
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import DynamicCuboid
        from isaacsim.sensors.camera import Camera
        from omni.physx import get_physx_scene_query_interface
        from pxr import UsdGeom
        from PIL import Image
        import numpy as np

        from closed_loop_v8.geometry import camera_quaternion
        from closed_loop_v8.stage_geometry import mount_stage_geometry

        world = World(stage_units_in_meters=1., physics_dt=1/120)
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        baseline = dict(scenario)
        baseline.pop('source_object_colliders')
        volumes = mount_stage_geometry(stage, baseline, lambda _: None)
        assert volumes >= 1, 'expected the deployed NuRec scene'
        camera = Camera('/World/Cameras/FlatbedVerification', resolution=(960,720))
        camera.initialize()
        target = np.asarray(specification['pose_world']) + [0., 0., 1.]
        eye = target + [-1.5, 3., 19.]
        camera.set_world_pose(position=eye, orientation=camera_quaternion(eye,target), camera_axes='usd')
        camera.set_clipping_range(.05, 240.)

        def capture(name):
            for _ in range(5):
                world.render()
            rgb = np.asarray(camera.get_rgba())[:,:,:3].astype(np.uint8)
            assert rgb.shape==(720,960,3) and rgb.mean()>3.
            Image.fromarray(rgb).save(args.output/name, quality=93)

        query = get_physx_scene_query_interface()
        prefix = '/World/SourceObjects/EastFlatbed'
        boxes = specification['boxes']
        points = {name:[*box['center_world'][:2],box['center_world'][2] + box['size'][2]/2]
                  for name,box in boxes.items()}

        def rays():
            results = {}
            for name, (x,y,top) in points.items():
                hit = query.raycast_closest((x,y,top+3.),(0.,0.,-1.),12.)
                results[name] = dict(hit=bool(hit['hit']), collider=hit.get('collision'),
                                     position=list(hit['position']) if hit['hit'] else None)
            return results

        world.reset()
        for _ in range(4):
            world.step(render=False)
        initial_hits = rays()
        assert all(not str(hit['collider']).startswith(prefix) for hit in initial_hits.values())
        capture('source_vehicle_native.jpg')

        x, y, top = points['Cab']
        start = np.array([x, y, top + 1.2])
        probe = world.scene.add(DynamicCuboid('/World/Probe', name='gravity_probe',
                                              position=start, size=.20,
                                              color=np.array([.05,.75,.9]), mass=.5))
        world.reset()
        for _ in range(180):
            world.step(render=False)
        baseline_z = float(probe.get_world_pose()[0][2])
        assert baseline_z < top - .45, (baseline_z,top)

        world.stop()
        mount_stage_geometry(stage, {'source_object_colliders': scenario['source_object_colliders']}, lambda _: None)
        world.reset()
        for _ in range(180):
            world.step(render=False)
        pose = probe.get_world_pose()[0].tolist()
        speed = float(np.linalg.norm(probe.get_linear_velocity()))
        passed_contact = (math.dist(pose[:2], start[:2]) < .10 and abs(pose[2] - top - .10) < .045
                          and speed < .035)
        world.stop()
        world.scene.remove_object('gravity_probe')
        world.reset()
        for _ in range(4):
            world.step(render=False)
        fitted_hits = rays()
        for name, hit in fitted_hits.items():
            assert hit['hit'] and hit['collider'] == f'{prefix}/{name}', hit
            assert abs(hit['position'][2] - points[name][2]) < .025, hit
        report = dict(passed=passed_contact, native_physx=True, nurec_volumes=volumes,
                      source_ply_sha256=specification['source_ply_sha256'],
                      asset_sha256=specification['sha256'], baseline_rays=initial_hits,
                      fitted_rays=fitted_hits, probe_start_world_m=start.tolist(),
                      probe_baseline_z_m=baseline_z, probe_final_world_m=pose,
                      probe_final_speed_m_s=speed, metric_calibrated=False)
        (args.output/'flatbed_physics.json').write_text(json.dumps(report,indent=2)+'\n', encoding='utf-8')
        print(json.dumps(report), flush=True)
        assert passed_contact, report
    except Exception:
        traceback.print_exc()
        raise
    finally:
        app.close()


if __name__ == '__main__':
    main()
