"""Find a near-level maintenance site on the existing factory road geometry."""

import numpy as np
from scipy.ndimage import maximum_filter, minimum_filter

from .physical_contract import metric_status
from .scene_automation import SurfaceMap


MAX_RELIEF = .012
FOOTPRINT_RADIUS = 2.8


def select_site(surface, arena_center):
    if surface.body_clear_safe is None:
        raise ValueError('scene_002 is missing the audited clear ground mask')
    radius = int(np.ceil(FOOTPRINT_RADIUS / surface.step))
    size = 2 * radius + 1
    safe = surface.safe & surface.body_clear_safe & np.isfinite(surface.reference)
    supported = minimum_filter(safe, size=size, mode='constant', cval=0)
    relief = (maximum_filter(np.where(safe, surface.reference, -np.inf), size=size)
              - minimum_filter(np.where(safe, surface.reference, np.inf), size=size))
    cells = np.argwhere(supported & (relief <= MAX_RELIEF))
    positions = cells * surface.step + surface.origin
    distances = np.linalg.norm(positions - arena_center, axis=1)
    near_arena = (distances >= 9.) & (distances <= 35.)
    if not near_arena.any():
        raise ValueError('scene_002 has no verified near-level workcell beside the patrol arena')
    cells, positions = cells[near_arena], positions[near_arena]
    preferred = np.asarray(arena_center) + np.array([12., 0.])
    index = int(np.argmin(np.linalg.norm(positions - preferred, axis=1)))
    point = positions[index]
    return np.array([*point, surface.z(point, reference=True)]), float(relief[tuple(cells[index])])


def factory_site(scenario):
    if scenario.get('scene_id') != 'scene_002' or not scenario.get('require_nurec'):
        raise ValueError('the factory maintenance workcell requires the accepted scene_002 reconstruction')
    if not scenario.get('terrain_visible') or not scenario.get('gaussian_activity_exclusion'):
        raise ValueError('the factory maintenance workcell requires the shared visible road mesh')
    if scenario.get('collision_boxes'):
        raise ValueError('additional box colliders have not been evaluated at the maintenance workcell')
    surface = SurfaceMap.load(scenario['navigation_map'])
    origin, relief = select_site(surface, scenario['cooperation']['arena']['center'])
    info = {
        'id': 'scene_002',
        'label': 'scene_002 · 厂区现场清障',
        'factory_origin_world': origin.tolist(),
        'ground_relief_m': relief,
        'metric_status': metric_status(scenario),
        'ground': 'shared_factory_road_mesh',
        'source_ply_sha256': scenario.get('source_ply_sha256'),
    }
    return origin, info
