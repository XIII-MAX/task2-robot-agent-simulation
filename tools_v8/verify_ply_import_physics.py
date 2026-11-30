"""Accept a PLY's imported terrain and static obstacles in native PhysX."""

import argparse
import json
import os
from pathlib import Path
import traceback

import numpy as np

from closed_loop_v8.physical_contract import static_points
from closed_loop_v8.scene_physics_import import file_hash, physics_files


def probes(path, scene, layer):
    with np.load(path, allow_pickle=False) as mesh:
        vertices, faces = mesh['vertices'], mesh['faces']
    if (vertices.ndim != 2 or vertices.shape[1] != 3 or not np.isfinite(vertices).all()
            or faces.ndim != 2 or faces.shape[1] != 3 or not len(faces)
            or faces.dtype.kind not in 'iu' or faces.min() < 0 or faces.max() >= len(vertices)):
        raise ValueError(f'invalid collision mesh for {layer}')
    vertices = static_points(vertices, scene, layer)
    selected = faces[np.linspace(0, len(faces)-1, min(len(faces),192), dtype=int)]
    triangles = vertices[selected]
    normals = np.cross(triangles[:,1]-triangles[:,0], triangles[:,2]-triangles[:,0])
    lengths = np.linalg.norm(normals,axis=1)
    valid = lengths > 1e-6
    return triangles[valid].mean(axis=1), normals[valid] / lengths[valid,None]


def run(config, output, gpu):
    scene = json.loads(config.read_text(encoding='utf-8'))
    config_hash = file_hash(config)
    files = physics_files(config, scene)
    terrain = probes(files['terrain_npz'], scene, 'terrain')
    obstacles = probes(files['obstacle_mesh_npz'], scene, 'obstacles')
    with np.load(files['navigation_map'], allow_pickle=False) as nav:
        if 'safe' not in nav or not nav['safe'].any():
            raise ValueError('imported PLY has no verified navigable ground')

    os.environ.setdefault('ACCEPT_EULA','Y')
    os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
    from isaacsim import SimulationApp

    app = SimulationApp(dict(headless=True,multi_gpu=False,active_gpu=gpu,physics_gpu=gpu,width=640,height=360))
    try:
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import DynamicCuboid
        from omni.physx import get_physx_scene_query_interface
        import omni.usd
        from pxr import UsdGeom

        from closed_loop_v8.stage_geometry import mount_stage_geometry

        world = World(stage_units_in_meters=1.,physics_dt=1/120)
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
        if not mount_stage_geometry(stage,scene,lambda _:None):
            raise ValueError('PLY import did not mount its NuRec reconstruction')
        world.reset()
        for _ in range(4):
            world.step(render=False)
        query = get_physx_scene_query_interface()

        def ray_hits(samples, path):
            results = []
            for point,normal in zip(*samples):
                for direction in (normal,-normal):
                    hit = query.raycast_closest(tuple(point + .12*direction), tuple(-direction), .21)
                    if hit.get('collision') == path and np.linalg.norm(np.asarray(hit['position'])-point)<.035:
                        results.append((point,normal))
                        break
            return results

        road = ray_hits(terrain,'/World/Collision/Terrain')
        objects = ray_hits(obstacles,'/World/Collision/SceneObstacles')
        if not road or not objects:
            raise ValueError('PhysX did not hit both the ground and the static obstacle meshes')
        flat = [point for point,normal in road if abs(normal[2])>.985]
        if not flat:
            raise ValueError('no flat native support was identified for the contact probe')
        bodies = []
        # Try several checked locations since a small triangle can adjoin a hole.
        for number,point in enumerate(flat[:4]):
            bodies.append(world.scene.add(DynamicCuboid(f'/World/ImportProbe{number}',name=f'import_probe_{number}',
                                                        position=point+[0.,0.,.35],size=.08,mass=.15)))
        world.reset()
        for _ in range(144):
            world.step(render=False)
        contact = any(abs(body.get_world_pose()[0][2]-point[2]-.04)<.045
                      and np.linalg.norm(body.get_linear_velocity())<.05 for body,point in zip(bodies,flat))
        if not contact:
            raise ValueError('physically dropped probes did not settle on imported ground')
        result = dict(passed=True,native_physx=True,config_sha256=config_hash,
                      terrain_ray_hits=len(road),obstacle_ray_hits=len(objects),ground_contact=True)
        output.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
        print(json.dumps(result),flush=True)
    except Exception:
        traceback.print_exc()
        raise
    finally:
        app.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--gpu',type=int,default=0)
    args = parser.parse_args()
    run(args.config,args.output,args.gpu)
