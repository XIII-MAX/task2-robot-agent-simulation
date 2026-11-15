"""Verify a completed real-Agent incident run before presenting/exporting it."""
import argparse,hashlib,json
from pathlib import Path


def verify(root):
    root=Path(root).resolve();summary=json.loads((root/'summary.json').read_text());manifest=json.loads((root/'manifest.json').read_text())
    def require(condition,message):
        if not condition:raise ValueError(message)
    require(summary.get('completed') and summary.get('mode')=='live' and summary.get('model_live_verified') and summary.get('inference_drained'),'full live mission has not completed and drained')
    require(len(manifest.get('robots',[]))>=10,'ten physical robots required')
    require(set(manifest['robots'])<=set(summary['live_evidence']['agents_with_action_receipts']),'missing real model action receipts')
    progress=summary['patrol'];require(progress.get('complete'),'assigned patrol routes incomplete')
    require(all(v['fraction']>=.999 for v in progress['coverage'].values()),'actual nominal footprint coverage incomplete')
    incident=summary['incident_mission'];obj=incident['incident'];require(obj['status']=='contained','anomaly not verified/isolated')
    events=[json.loads(line) for line in (root/'events.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()]
    names={e['event'] for e in events}
    responses={(e.get('owner'),e.get('response_id')) for e in events if e.get('event')=='model_response' and e.get('mode')=='live' and e.get('status')=='success'}
    require(all((r.get('owner'),r.get('response_id')) in responses for r in summary['live_evidence']['action_receipts'].values()),'action receipt has no matching actual model-response log')
    required={'incident_injected','incident_detected','incident_report_delivered','incident_assigned','incident_verified','incident_contained','patrol_resumed','incident_mission_completed','mission_completed'}
    require(required<=names,'missing actual anomaly lifecycle event: '+str(sorted(required-names)))
    require(any(e.get('event')=='incident_mission_completed' and e.get('phase')=='completed' for e in incident.get('timeline',[])),'missing completed incident timeline state')
    dispatch=next(e for e in events if e['event']=='skill_requested' and e['skill']=='assign_response' and e['result'].get('status')=='succeeded')
    require(dispatch.get('model_receipt',{}).get('mode')=='live','dispatch is not backed by a live model response')
    receipt=dispatch['model_receipt'];require((receipt.get('owner'),receipt.get('response_id')) in responses,'dispatch response is absent from the model log')
    for skill in ('verify','isolate'):
        actions=[a for a in summary['actions'] if a['skill']==skill and a['status']=='succeeded' and a['args'].get('object_id')==obj['id']]
        require(bool(actions),'missing successful '+skill)
    evidence=summary['objects'][obj['id']]['evidence'];path=Path(evidence['rgb_path']).resolve()
    require(path.is_relative_to(root) and path.is_file(),'inspection RGB is outside this run or missing')
    require(hashlib.sha256(path.read_bytes()).hexdigest()==evidence['rgb_sha256'],'inspection evidence digest differs')
    require(evidence.get('generative_repair_applied') is False,'inspection evidence is not raw simulation RGB')
    require(evidence.get('rendered_alert_roi_red_fraction',0)>=.05,'inspection RGB does not contain the rendered alert marker')
    require(evidence.get('ray_hit_path','').startswith('/World/Incidents/'+obj['id']),'inspection ray did not hit the incident')
    require(summary['surface_guard']['violations']==0 and summary['surface_guard']['gaussian_body_violations']==0,'physical guard violations')
    return {'passed':True,'recording':str(root),'sim_seconds':summary['sim_time'],'wall_seconds':summary['wall_time'],
        'robots':len(manifest['robots']),'detector':obj['detected_by'],'responder':obj['assigned_actor'],
        'anomaly_resolution':obj['resolution'],'nominal_footprint':progress['coverage'],
        'real_rgb_ground_truth_available':False,'source':'actual Isaac physics, native RGB and live-model tool receipts; no VLM recognition or physical repair claim'}


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--recording',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();report=verify(a.recording);path=Path(a.output)
    if path.exists():raise ValueError('refusing to overwrite acceptance')
    path.write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
