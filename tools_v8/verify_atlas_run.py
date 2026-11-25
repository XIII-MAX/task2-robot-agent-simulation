"""Check the same-scene ATLAS demo against live model and native physics evidence."""

import argparse
import hashlib
import json
import math
from pathlib import Path


def require(condition, message):
    if not condition:
        raise ValueError(message)


def verify(folder):
    folder = Path(folder)
    summary = json.loads((folder/'summary.json').read_text(encoding='utf-8'))
    events = [json.loads(line) for line in (folder/'events.jsonl').read_text(encoding='utf-8').splitlines()]

    def one(name):
        matches = [row for row in events if row['event']==name]
        require(len(matches)==1,f'expected exactly one {name}')
        return matches[0]

    continuous = summary.get('continuous_patrol', {})
    resumed = continuous.get('resumed_at')
    finished = summary['completed'] or (continuous.get('enabled') and resumed is not None
                                        and summary.get('stopped_by_user'))
    require(finished and summary['native_physics'] and summary['model_live_verified'],
            'expected a completed native, live-model run')
    require(summary['surface_guard']['violations']==0,'native road support was violated')
    patrol = one('paired_patrol_completed')
    require(patrol['confirmed']==patrol['total']==5,'five air-ground pairs must confirm')
    pairs = {(row['air'],row['ground']) for row in patrol['pairs']}
    receipts = {(row['owner'],row['response_id']) for row in events
                if row['event']=='model_response' and row['status']=='success' and row['mode']=='live'}
    pair_reports = {(row['agent_id'],row['body']['recipient']):row['body']['response_id'] for row in events
                    if row['event']=='search_sector_visited' and row['body'].get('patrol_pair')}
    expected = pairs | {(ground,air) for air,ground in pairs}
    require(set(pair_reports)==expected and all((a,pair_reports[a,b]) in receipts for a,b in expected),
            'each pair must reach its checkpoint and exchange reports with its own model receipts')

    incident = one('lane_incident_confirmed')['observation']
    deployment = one('patrol_maintenance_dispatched')
    spawn = one('patrol_maintenance_spawned')
    grasp = one('patrol_grasp_verified')
    passage = one('patrol_maintenance_released')
    clear = one('lane_incident_verified_clear')
    collider = incident['collider']
    require(collider==one('lane_fixture_placed')['prim']==grasp['collider']==passage['collider']==clear['known_collider'],
            'all physical stages must reference the same obstruction')
    require(deployment['plan_source']=='localized_incident_and_native_support'
            and incident['sim_time']<=deployment['sim_time']<spawn['sim_time']
            and spawn['deployment']==deployment['deployment_anchors'], 'invalid dynamic deployment')

    actions = [row for row in events if row['event']=='maintenance_message']
    if continuous.get('enabled'):
        resumed_event = one('fleet_patrol_resumed')
        require(resumed_event['sim_time']==resumed and resumed_event['scout']==incident['observer'],
                'expected patrol resumption after the same incident')
        followup = [row for row in actions if row['action']=='continue_lane_patrol']
        require(len(followup)==1 and followup[0]['sender']=='H1'
                and ('H1',followup[0]['receipt']['response_id']) in receipts,
                'H1 needs a live Agent decision to join the continuing patrol')
        require(any(row['event']=='search_sector_visited' and row['sim_time']>resumed
                    for row in events), 'fleet patrol did not continue after clearance')
        actions = [row for row in actions if row['action']!='continue_lane_patrol']
    require([row['action'] for row in actions]==['begin_patrol','report_obstruction','remove_obstruction',
            'report_release','verify_lane','report_passage'], 'maintenance actions out of order')
    require([row['sender'] for row in actions]==['H1','H1','M1','M1','H1','H1']
            and all((row['sender'],row['receipt']['response_id']) in receipts for row in actions),
            'maintenance action lacks the correct Agent receipt')
    require(actions[1]['evidence']['own_lane_obstruction_hits'][0]['collider']==collider
            and actions[2]['evidence']['h1_pick_authorization']['response_id']==actions[1]['receipt']['response_id']
            and actions[2]['evidence']['deployment_position_verified']
            and actions[1]['tick']<actions[2]['tick']<30*grasp['sim_time'],'Franka needs H1’s native confirmation')
    require(grasp['lift_m']>=.12 and actions[3]['evidence']['grasp_verified']
            and actions[3]['evidence']['reached_drop_zone'] and not actions[4]['evidence']['range_hits'],
            'grasp, confirmed placement and physical recheck are required')

    images = {row['image']:row['sha256'] for row in events if row['event']=='lane_camera_observation'}
    responses = [row for row in events if row['event']=='lane_vision_response']
    require(len(responses)>=4 and [row['status'] for row in responses[-2:]]==['clear','clear']
            and any(row['image']==incident['image'] and row['status']=='blocked' for row in responses)
            and any(row['image']==clear['image'] and row['status']=='clear' for row in responses),
            'expected native before/after images with visual receipts')
    for response in responses:
        path = (folder/response['image']).resolve()
        require(path.is_relative_to((folder/'frames').resolve()),'camera frame lies outside the run')
        with path.open('rb') as stream:
            digest = hashlib.file_digest(stream,'sha256').hexdigest()
        require(digest==images[response['image']]==response['image_sha256']
                and (incident['observer'],response['receipt']['response_id']) in receipts,
                'camera artifact or model receipt mismatch')

    frames = (folder/'frames.jsonl').open(encoding='utf-8')
    with frames:
        first = None
        director_pairs = set()
        for row in map(json.loads,frames):
            pair = row.get('camera',{}).get('director_pair')
            if pair and not {'H1','M1'}<=row['agents'].keys():
                director_pairs.add((pair['air'],pair['ground']))
            if first is None and {'H1','M1'}<=row['agents'].keys():
                first = row
    require(director_pairs==pairs and first is not None, 'recording must show every pair and both responders')
    for actor,tolerance in (('H1',.18),('M1',.025)):
        require(math.dist(first['agents'][actor]['position'][:2],spawn['deployment'][actor][:2])<=tolerance,
                f'{actor} did not enter at the recorded anchor')
    return dict(run=folder.parent.name, pairs=5, pair_reports=len(pair_reports), incident=incident['id'],
                visited=summary['search_mission']['visited_count'], status='resolved')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording',type=Path)
    args = parser.parse_args()
    print(json.dumps(verify(args.recording),ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
