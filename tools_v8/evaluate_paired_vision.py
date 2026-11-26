"""Compare recordings with the same scenario and deliberately seeded lane fixture."""

import argparse
import hashlib
import json
from pathlib import Path


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_events(path):
    with path.open(encoding='utf-8') as stream:
        return [json.loads(line) for line in stream]


def verified_artifact(folder, path, expected):
    artifact = (folder / path).resolve()
    require(artifact.is_relative_to(folder.resolve()), 'artifact is outside recording')
    require(hashlib.sha256(artifact.read_bytes()).hexdigest() == expected, 'recorded evidence hash mismatch')
    return artifact


def describe(folder, summary, events, checkpoint):
    def first(name):
        return next((event for event in events if event['event'] == name), None)

    rows = read_events(folder / 'frames.jsonl')
    frame = next(row for row in reversed(rows) if row['sim_time'] <= checkpoint)
    search = frame['search_mission']
    dispatched, cleared = first('patrol_maintenance_dispatched'), first('lane_incident_verified_clear')
    resumed = first('fleet_patrol_resumed')
    discovered = first('lane_incident_confirmed')
    air, linked = first('lane_candidate_received'), first('air_ground_association')
    verified = False
    if air and linked and linked.get('message_id'):
        evidence = air['evidence']
        require(air['message_id'] == linked['message_id'], 'unrelated air evidence')
        require(discovered and dispatched, 'ground confirmed evidence lacks deployment')
        require(air['sim_time'] <= linked['confirmed_at'] <= dispatched['sim_time'], 'handoff order invalid')
        require(evidence['collider'] == discovered['observation']['collider'] == linked['ground_range']['collider'],
                'air and ground ranged different objects')
        receipts = {(row.get('owner'), row.get('response_id'))
                    for row in events if row['event']=='model_response' and row.get('mode')=='live'}
        for identity, receipt in ((linked['air']['observer'], linked['air_receipt']),
                                  (linked['ground']['observer'], linked['ground_receipt'])):
            require(receipt['owner'] == identity and (identity, receipt['response_id']) in receipts,
                    'visual evidence is missing its own model receipt')
        verified_artifact(folder, evidence['image'], evidence['image_sha256'])
        for kind in ('air', 'ground'):
            sample, lidar = linked[kind], linked[kind+'_lidar']
            verified_artifact(folder, sample['image'], sample['sha256'])
            scan = json.loads(verified_artifact(folder, lidar['path'], lidar['sha256']).read_text())
            require(sample['tick']==linked['tick'] and sample['sim_time']==scan['sim_time']==linked['sim_time']
                    and sample['observer']==scan['actor'], 'synchronized evidence timestamps or owners differ')
        verified = True
    return dict(visited=search['visited_count'], observation_coverage=search.get('observation_coverage'),
                shared_evidence_verified=verified, candidate_received_at=air['sim_time'] if air else None,
                ground_confirmed_at=discovered['observation']['sim_time'] if discovered else None,
                resumed_at=resumed['sim_time'] if resumed else None,
                visual_clear=bool(cleared), native_physics=summary['native_physics'],
                model_live_verified=summary['model_live_verified'],
                surface_violations=summary['surface_guard']['violations'])


def compare(baseline, shared):
    folders = [Path(baseline), Path(shared)]
    scenes = [json.loads((folder/'manifest.json').read_text())['scene'] for folder in folders]
    require(scenes[0]['source_ply_sha256']==scenes[1]['source_ply_sha256'], 'PLY inputs differ')
    visions = [scene['vision_maintenance'] for scene in scenes]
    require(visions[0].get('fixture_seed') is not None
            and visions[0]['fixture_seed']==visions[1].get('fixture_seed'), 'fixture seeds differ')
    require(not visions[0].get('air_scout') and visions[1].get('air_scout'), 'wrong comparison modes')
    require(scenes[0]['starts']==scenes[1]['starts'] and scenes[0]['navigation_map']==scenes[1]['navigation_map'],
            'robots or navigation differ')
    events = [read_events(folder/'events.jsonl') for folder in folders]
    placement = [next(event for event in rows if event['event']=='lane_fixture_placed') for rows in events]
    require(placement[0]['position_world']==placement[1]['position_world'], 'fixture positions differ')
    summaries = [json.loads((folder/'summary.json').read_text()) for folder in folders]
    checkpoint = min(row['sim_time'] for row in summaries)
    result = {name: describe(folder, summary, stream, checkpoint)
              for name, folder, summary, stream in zip(('baseline','shared'),folders,summaries,events)}
    return dict(result, fixture_seed=visions[0]['fixture_seed'], common_sim_time=checkpoint)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline')
    parser.add_argument('shared')
    parser.add_argument('--require-shared', action='store_true')
    args = parser.parse_args()
    report = compare(args.baseline,args.shared)
    if args.require_shared:
        require(report['shared']['shared_evidence_verified'] and report['shared']['visual_clear'],
                'shared live evidence or clearance was not verified')
    print(json.dumps(report,indent=2,ensure_ascii=False))
