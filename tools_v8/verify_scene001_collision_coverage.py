"""Check the deployed 001 collision shell, road, and separately authored asset in PhysX."""

import argparse
import json
import os
from pathlib import Path
import traceback


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene',type=Path)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    scenario = json.loads(args.scene.read_text(encoding='utf-8'))
    coverage = json.loads(Path(scenario['collision_coverage_report']).read_text(encoding='utf-8'))
    args.output.mkdir(parents=True,exist_ok=False)

    os.environ.setdefault('ACCEPT_EULA','Y')
    os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
    from isaacsim import SimulationApp

    app = SimulationApp(dict(headless=True,multi_gpu=False,active_gpu=1,physics_gpu=1,width=640,height=360))
    try:
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import DynamicCuboid
        from omni.physx import get_physx_scene_query_interface
        import numpy as np
        import omni.usd
        from pxr import UsdGeom

        from closed_loop_v8.stage_geometry import mount_stage_geometry

        world = World(stage_units_in_meters=1.,physics_dt=1/120)
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
        volumes = mount_stage_geometry(stage,scenario,lambda _:None)
        assert volumes > 0
        shell = '/World/Collision/SceneObstacles'
        query = get_physx_scene_query_interface()
        world.reset()
        for _ in range(6):
            world.step(render=False)

        def down(xy,z,distance):
            hit = query.raycast_closest((*xy,z),(0.,0.,-1.),distance)
            return dict(collider=hit.get('collision'), z=float(hit['position'][2]) if hit['hit'] else None)

        surveys = []
        for column in coverage['surveyed_columns']:
            z = column['surface_top']
            hit = down(column['position_xy'],z+.20,.36)
            assert hit['collider'] == shell and abs(hit['z']-z)<.025, (column,hit)
            surveys.append(dict(**column,hit=hit))

        roads = {}
        for actor,position in scenario['starts'].items():
            if actor.startswith('G'):
                hit = down(position[:2],position[2]+.5,1.8)
                assert hit['collider']=='/World/Collision/Terrain', (actor,hit)
                roads[actor] = hit

        flatbed = {}
        for name,box in scenario['source_object_colliders']['EastFlatbed']['boxes'].items():
            top = box['center_world'][2]+box['size'][2]/2
            hit = down(box['center_world'][:2],top+.2,.4)
            assert hit['collider']==f'/World/SourceObjects/EastFlatbed/{name}', hit
            flatbed[name] = hit

        sample = max(surveys,key=lambda row:row['point_support'])
        xy,top = sample['position_xy'], sample['surface_top']
        probe = world.scene.add(DynamicCuboid('/World/CollisionProbe',name='coverage_probe',
                                              position=np.array([*xy,top+1.1]),size=.18,mass=.5))
        world.reset()
        for _ in range(180):
            world.step(render=False)
        position = probe.get_world_pose()[0].tolist()
        speed = float(np.linalg.norm(probe.get_linear_velocity()))
        assert abs(position[2] - (top+.09)) < .035 and speed < .025, (position,speed,top)
        report = dict(passed=True, surveyed=len(surveys), surveys=surveys, road_spawns=roads,
                      authored_flatbed=flatbed, contact_probe=dict(landing_position=position,
                          final_speed=speed, expected_support_z=top), nu_rec_volumes=volumes)
        (args.output/'physx_coverage.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
        print(json.dumps({k:v for k,v in report.items() if k!='surveys'}),flush=True)
    except Exception:
        traceback.print_exc()
        raise
    finally:
        app.close()


if __name__ == '__main__':
    main()
