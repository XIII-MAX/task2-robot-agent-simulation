"""Check live camera and physics evidence across two placements and an empty lane."""

import argparse
import hashlib
import json
import math
from pathlib import Path

from tools_v8.verify_atlas_run import require, verify


def read_trial(folder):
    folder = Path(folder)
    summary = json.loads((folder/'summary.json').read_text(encoding='utf-8'))
    manifest = json.loads((folder/'manifest.json').read_text(encoding='utf-8'))
    events = [json.loads(line) for line in (folder/'events.jsonl').read_text(encoding='utf-8').splitlines()]
    require(summary['native_physics'] and summary['model_live_verified'],
            'pilot requires native simulation and live model receipts')
    config = manifest['scene']['vision_maintenance']
    return folder, summary, config, events


def check_image(folder, image, digest):
    path = (folder/image).resolve()
    require(path.is_relative_to((folder/'frames').resolve()), 'invalid evidence path')
    require(hashlib.sha256(path.read_bytes()).hexdigest() == digest, 'camera evidence digest mismatch')


def event_of(events, name):
    matches = [entry for entry in events if entry['event'] == name]
    require(len(matches) == 1, f'expected exactly one {name}')
    return matches[0]


def verify_loaded(folder):
    folder, summary, config, events = read_trial(folder)
    result = verify(folder)
    asset = config['interaction_asset']
    mounted = event_of(events, 'lane_interaction_asset_mounted')
    incident = event_of(events, 'lane_incident_confirmed')['observation']
    handoff = event_of(events, 'lane_candidate_received')
    air = handoff['evidence']
    released = next(row['evidence'] for row in events
                    if row['event'] == 'maintenance_message' and row['action'] == 'report_release')
    require(mounted['asset_id'] == asset['id'] == incident['asset_id']
            and mounted['asset_sha256'] == asset['sha256']
            and mounted['prim'] == incident['collider'] == released['collider'],
            'USD assembly, perception and release must refer to the same object')
    require(incident['dual_view_confirmed'] and air['collider'] == incident['collider']
            and air['observer'] == config['air_scout'] and handoff['agent_id'] == config['scout'],
            'G2 must independently agree with the U2 report')
    before = event_of(events, 'lane_fixture_placed')['position_world']
    require(math.dist(before, released['initial_world_m']) < .12, 'unexplained object displacement before the pick')
    require(math.dist(released['recovery_world_m'][:2], asset['recovery_xy_m']) < 1e-6
            and math.dist(released['released_world_m'], released['recovery_world_m']) <= .085
            and released['release_speed_m_s'] < .04 and released['settled_s'] >= .5,
            'the original rigid body must settle in the fixed recovery zone')
    air_before = next(row for row in events if row['event'] == 'air_lane_vision_response'
                      and row['image'] == air['image'] and row['status'] == 'blocked')
    check_image(folder, air_before['image'], air_before['sample']['sha256'])
    result.update(asset_id=asset['id'], asset_sha256=asset['sha256'], collider=incident['collider'],
                  detected_world_m=incident['position'], initial_world_m=released['initial_world_m'],
                  final_world_m=released['released_world_m'], recovery_world_m=released['recovery_world_m'],
                  lift_m=released['lift_m'], settled_s=released['settled_s'],
                  resumed_at_s=summary.get('continuous_patrol', {}).get('resumed_at'),
                  before_air=air_before['image'], before_ground=incident['image'],
                  after_ground=event_of(events, 'lane_incident_verified_clear')['image'])
    return result


def verify_empty(folder):
    folder, summary, config, events = read_trial(folder)
    require(not config['test_obstruction'] and summary['completed'] and summary['vision']['phase'] == 'clear_lane',
            'empty trial did not confirm an open lane')
    require(summary['vision']['air_ground']['phase'] == 'clear', 'U2 did not independently confirm the empty lane')
    require(not any(e['event'] in {'lane_fixture_placed', 'lane_incident_confirmed', 'patrol_maintenance_dispatched',
                                   'patrol_maintenance_spawned', 'patrol_grasp_verified'} for e in events),
            'the empty lane triggered an object or a maintenance action')
    clear = event_of(events, 'lane_clear_without_dispatch')
    shots = [e for e in events if e['event'] == 'lane_vision_response' and e['status'] == 'clear']
    require(len(shots) >= 2 and shots[-1]['image'] == clear['image'], 'missing repeated clear observation')
    for shot in shots[-2:]:
        check_image(folder, shot['image'], shot['image_sha256'])
    return dict(run=folder.parent.name, status='clear_without_dispatch', ground_frames=len(shots), after_ground=clear['image'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('placement_a', type=Path)
    parser.add_argument('placement_b', type=Path)
    parser.add_argument('empty_lane', type=Path)
    args = parser.parse_args()
    a, b = [verify_loaded(path) for path in (args.placement_a, args.placement_b)]
    require(a['asset_sha256'] == b['asset_sha256']
            and math.dist(a['initial_world_m'], b['initial_world_m']) >= .05,
            'two genuinely different placements of the same asset are required')
    require(math.dist(a['recovery_world_m'], b['recovery_world_m']) < .025,
            'both objects must be moved to the same recovery zone')
    require(any(run['resumed_at_s'] is not None for run in (a, b)), 'continuous patrol resumption has not been verified')
    print(json.dumps(dict(accepted=True, placements=[a,b], empty_lane=verify_empty(args.empty_lane)),
                     indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
