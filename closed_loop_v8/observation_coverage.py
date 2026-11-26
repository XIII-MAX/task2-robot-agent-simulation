"""Sample camera line of sight to georeferenced patrol probes."""

import math

import numpy as np

from .sensors import sensor_camera_pose


class ObservationCoverage:
    def __init__(self, adapter, sectors):
        from omni.physx import get_physx_scene_query_interface

        self.adapter = adapter
        self.query = get_physx_scene_query_interface()
        self.probes = {'ground': {}, 'aerial': {}}
        self.planned = {'ground': 0, 'aerial': 0}
        self.observed = {'ground': set(), 'aerial': set()}
        for sector in sectors:
            kind = sector['kind']
            self.planned[kind] += 1
            xy = sector['position'][:2]
            try:
                elevation = adapter.surface_map.z(xy, reference=True)
            except ValueError:
                continue
            self.probes[kind][sector['id']] = np.array([*xy, elevation + .15])

    def update(self, states):
        for actor, state in states.items():
            kind = state['kind']
            if kind == 'aerial':
                eye = np.asarray(state['position']) + [0., 0., -.045]
                forward = np.array([0., 0., -1.])
                focal = self.adapter.effective_focal(actor)
                maximum = 300.
            else:
                eye, target = sensor_camera_pose(state, 'onboard',
                                                ground_mount=self.adapter.scenario.get('ground_camera_mount'))
                forward = target - eye
                forward /= np.linalg.norm(forward)
                focal = 15.
                maximum = 18.
            candidates = []
            for probe, point in self.probes[kind].items():
                if probe in self.observed[kind]:
                    continue
                delta = point - eye
                distance = float(np.linalg.norm(delta))
                depth = float(delta @ forward)
                # Use the inscribed circle of the narrower camera field of view.
                if 0.1 < distance <= maximum and depth > 0.1:
                    radius = depth * 20.955 * 9 / (2 * focal * 16)
                    if max(0., distance**2 - depth**2) <= radius**2:
                        candidates.append((distance, probe, delta))
            candidates.sort(key=lambda row: row[0])
            for distance, probe, delta in candidates[:6]:
                hit = self.query.raycast_closest(eye.tolist(), (delta/distance).tolist(), max(.05, distance-.10))
                if not hit.get('hit') or math.isclose(float(hit['distance']), distance, abs_tol=.12):
                    self.observed[kind].add(probe)

    def snapshot(self):
        return {
            'scope': 'sampled native camera frustums and PhysX line of sight to georeferenced probes',
            'ground': self._kind('ground'), 'aerial': self._kind('aerial'),
        }

    def _kind(self, kind):
        return dict(observed=len(self.observed[kind]), probes=len(self.probes[kind]),
                    planned=self.planned[kind])
