"""Find a near-level maintenance site on the existing factory road geometry."""

from dataclasses import dataclass

import numpy as np
from scipy.ndimage import maximum_filter, minimum_filter

from .physical_contract import metric_status
from .scene_automation import SurfaceMap


MAX_RELIEF = .012
FOOTPRINT_RADIUS = 2.8


@dataclass(frozen=True)
class DeploymentSite:
    base: tuple[float, float, float]
    entry: tuple[float, float, float]
    drop: tuple[float, float, float]


def plan_incident_site(surface, target, fleet_positions, native_support, *, recovery_xy=None, recovery_height=None):
    """Choose level support and clear approaches relative to a localized object."""
    from .maintenance import CHECKPOINT_X, DROP, EXIT_X, LANE_Y, PICKUP

    target = np.asarray(target, dtype=float)
    if target.shape != (3,) or not np.isfinite(target).all():
        raise ValueError('localized incident position is invalid')
    if not surface.is_safe(target[:2]) or not surface.body_is_clear(target[:2]):
        raise ValueError('localized incident is outside the supported road')
    target_ground = surface.z(target[:2], reference=True)
    if not .012 <= target[2]-target_ground <= .09:
        raise ValueError('localized incident is outside the low-object grasp envelope')
    peers = [np.asarray(position[:2], dtype=float) for position in fleet_positions]
    offsets = ((0.,0.), (.035,0.), (-.035,0.), (0.,.035), (0.,-.035),
               (.065,.035), (.065,-.035), (-.065,.035), (-.065,-.035))
    footprint = ((0.,0.),(.19,0.),(-.19,0.),(0.,.19),(0.,-.19))
    for shift in offsets:
        base = target[:2] - np.asarray(PICKUP[:2]) + shift
        z = surface.z(base, reference=True) if surface.is_safe(base) else target_ground
        if abs(z-target_ground) > MAX_RELIEF:
            continue
        for entry_x in (-1.65,-1.48,-1.82,-2.0):
            entry = base + [entry_x, LANE_Y]
            drops = ([np.asarray(recovery_xy, dtype=float)] if recovery_xy is not None else
                     [base + [drop_x,DROP[1]] for drop_x in (DROP[0], DROP[0]-.09, DROP[0]+.09)])
            for drop in drops:
                if recovery_xy is not None and not .35 <= np.linalg.norm(drop-base) <= .73:
                    continue
                corridor = [base+[x, LANE_Y+y] for x in np.linspace(entry_x,EXIT_X+.15,16)
                            for y in (0.,-.19,.19)]
                samples = corridor + [base+delta for delta in footprint] + [drop+delta for delta in footprint]
                if any(not surface.is_safe(p) or not surface.body_is_clear(p)
                       or abs(surface.z(p,reference=True)-z)>MAX_RELIEF for p in samples):
                    continue
                if any(min(np.linalg.norm(peer-p) for p in samples)<.66 for peer in peers):
                    continue
                support = [base,entry,base+[CHECKPOINT_X,LANE_Y],base+[EXIT_X,LANE_Y],drop]
                if not all(native_support([*p,z]) for p in support):
                    continue
                return DeploymentSite(tuple([*base,z]),tuple([*entry,z+1.05]),
                                      tuple([*drop,z+(DROP[2] if recovery_height is None else recovery_height)]))
    raise ValueError('no supported H1 entry and Franka worksite within reach of the localized incident')


def select_site(surface, arena_center, preferred=None):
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
    near_arena = ((distances >= 5.6) & (distances <= 15.)) if preferred is not None else (
        (distances >= 9.) & (distances <= 35.))
    if not near_arena.any():
        raise ValueError('scene_002 has no verified near-level workcell beside the patrol arena')
    cells, positions = cells[near_arena], positions[near_arena]
    wanted = np.asarray(preferred if preferred is not None else np.asarray(arena_center) + [12., 0.])
    offsets = np.linalg.norm(positions - wanted, axis=1)
    index = int(np.argmin(offsets))
    if preferred is not None and offsets[index] > .01:
        raise ValueError('reviewed maintenance staging point no longer has level road support')
    point = positions[index]
    return np.array([*point, surface.z(point, reference=True)]), float(relief[tuple(cells[index])])


def factory_site(scenario):
    scene_id = scenario.get('scene_id')
    if scene_id not in ('scene_001','scene_002') or not scenario.get('require_nurec'):
        raise ValueError('the factory maintenance workcell requires an accepted reconstruction')
    if not scenario.get('terrain_visible') or not scenario.get('gaussian_activity_exclusion'):
        raise ValueError('the factory maintenance workcell requires the shared visible road mesh')
    if scenario.get('collision_boxes'):
        raise ValueError('additional box colliders have not been evaluated at the maintenance workcell')
    surface = SurfaceMap.load(scenario['navigation_map'])
    showcase = scenario.get('maintenance_showcase', {})
    if scene_id == 'scene_001':
        from .maintenance import PICKUP

        vision = scenario['vision_maintenance']
        point = np.asarray(vision['worksite_xy'], dtype=float)
        station = vision['station_xy']
        if point.shape != (2,) or not surface.is_safe(point) or not surface.body_is_clear(point):
            raise ValueError('scene_001 fixture position is outside the clear road')
        if not surface.is_safe(station) or not surface.body_is_clear(station):
            raise ValueError('scene_001 observation station is outside the clear road')
        origin = np.array([*point, surface.z(point, reference=True)])
        # Check the same deployment footprint for the full fixture offset envelope.
        for dx in (-.08, 0., .08):
            plan_incident_site(surface, origin + PICKUP + [dx, 0., 0.],
                               [station], lambda _: True)
        relief = None
    else:
        origin, relief = select_site(surface, scenario['cooperation']['arena']['center'], showcase.get('worksite_xy'))
    info = {
        'id': scene_id,
        'label': f'{scene_id} · 厂区现场清障',
        'factory_origin_world': origin.tolist(),
        'ground_relief_m': relief,
        'deployment_relief_limit_m': MAX_RELIEF,
        'metric_status': metric_status(scenario),
        'ground': 'shared_factory_road_mesh',
        'source_ply_sha256': scenario.get('source_ply_sha256'),
    }
    return origin, info
