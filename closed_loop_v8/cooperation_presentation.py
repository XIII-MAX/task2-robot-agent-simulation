"""Bounded live UI snapshots; replay reads recorded public snapshots only."""
import bisect
from urllib.parse import quote

def cooperation_state(controller,base,parent,root,manifest,summary,process,stopping,at):
    from .console import read_json
    snapshot=read_json(root/'public_snapshot.json',{});duration=snapshot.get('frame',{}).get('sim_time',0.)
    if at is not None:
        controller.cache.retain([root/'frames.jsonl']);frames=controller.cache.read(root/'frames.jsonl')
        if frames:
            row=frames[max(0,bisect.bisect_right([f['sim_time'] for f in frames],float(at))-1)]
            snapshot=dict(row.get('public_state',{}),recorded_image=row['image'],recorded_cameras=row.get('cameras',{}))
    frame=snapshot.get('frame');alive=bool(process and process.poll() is None)
    stopped=bool(summary.get('stopped_by_user') or stopping or (parent/'stopped.json').exists())
    phase='stopping' if stopping and alive else 'completed' if summary.get('completed') else 'stopped' if stopped else 'incomplete' if summary and not summary.get('prepared') else 'running' if alive and frame else 'starting' if alive else 'failed'
    if alive and read_json(parent/'mission.json',{}).get('prepare_only'):phase='ready' if summary.get('prepared') else 'preparing'
    def url(name):return '/image?run='+quote(parent.name)+'&name='+quote('recording/'+name)
    images={'overview':url(snapshot['recorded_image'])} if snapshot.get('recorded_image') else {}
    images.update({a:url(p) for a,p in snapshot.get('recorded_cameras',{}).items()})
    vision = (frame or {}).get('cooperation_mission', {}).get('vision', {})
    lane_observation = vision.get('last') or {}
    if lane_observation.get('image'):
        images['lane_evidence'] = url(lane_observation['image'])
    lane_incident = vision.get('incident') or {}
    if lane_incident.get('image'):
        images['lane_incident_evidence'] = url(lane_incident['image'])
    bundle = (vision.get('air_ground') or {}).get('bundle') or {}
    for side in ('air', 'ground'):
        shot = bundle.get(side) or {}
        if shot.get('image'):
            images['lane_sync_'+side] = url(shot['image'])
    return dict(base,phase=phase,viewer_available=alive and bool(frame),worker_alive=alive,run_id=parent.name,mission=manifest.get('mission','联合围控'),
                actors=snapshot.get('actors',{}),frame=frame,images=images,scene=manifest.get('scene',{}),tasks=snapshot.get('tasks',manifest.get('tasks',{})),
                duration=duration,replay=at is not None,events=[],communications=snapshot.get('communications',[]),startup=read_json(root/'startup.json',{}),patrol={},
                decision_count=snapshot.get('decision_count',0),providers=sorted({p['provider'] for p in manifest.get('model_profiles',{}).values() if p}),
                verified=bool(summary.get('model_live_verified') and (summary.get('completed') or (summary.get('continuous_patrol') or {}).get('resumed_at') is not None)),summary={k:summary[k] for k in ['completed','sim_time','model_live_verified','surface_guard','cooperation','maintenance','vision','continuous_patrol'] if k in summary})
