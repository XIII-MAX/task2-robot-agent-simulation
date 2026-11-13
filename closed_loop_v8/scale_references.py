"""Scene-local reference proposals and acceptance of automatic scale evidence."""
import math
import numpy as np


def merge_proposals(proposals):
    unique=[]
    for item in sorted(proposals,key=lambda p:-p['confidence']):
        center=np.array(item['center_source'])
        if any(np.linalg.norm(center[:2]-np.array(other['center_source'])[:2])<min(item['length_source'],other['length_source'])*.6 for other in unique):continue
        unique.append(item)
    return unique


def require_scene_scale(evidence,source_sha256):
    if (evidence.get('source_ply_sha256')!=source_sha256 or evidence.get('method')!='same_scene_vehicle_stereo'
        or evidence.get('status')!='estimated' or evidence.get('independent_objects',0)<3 or evidence.get('reference_calibration')
        or evidence.get('identity_review',{}).get('status') not in ('agent_visually_reviewed','measured_reference')):
        raise ValueError('same-scene independent scale references required; transferred depth priors are not accepted')
    scale=evidence.get('scale')
    if type(scale) not in (int,float) or not math.isfinite(scale) or scale<=0:raise ValueError('invalid same-scene scale')
    return float(scale)


def reference_scale_consensus(measurements,source_sha256,prior_length=4.5):
    from .scene_automation import estimate_scale
    groups=[]
    for item in sorted(measurements,key=lambda x:-x['confidence']):
        group=next((g for g in groups if np.linalg.norm(np.array(item['center_source'])[:2]-np.array(g[0]['center_source'])[:2])<min(item['length_source'],g[0]['length_source'])*.6),None)
        if group is None:groups.append([item])
        else:group.append(item)
    objects=[]
    for group in groups:
        lengths=np.array([x['length_source'] for x in group]);median=float(np.median(lengths));spread=float(np.median(np.abs(lengths-median))/median)
        if spread>.15:continue
        item=dict(group[0],center_source=np.median([x['center_source'] for x in group],axis=0).tolist(),
                  length_source=median,width_source=float(np.median([x['width_source'] for x in group])),
                  distinct_views=len({x['view_pair'] for x in group}),relative_length_mad=spread,measurements=group,
                  scale_from_4_5m_length_prior=prior_length/median)
        objects.append(item)
    result=estimate_scale(objects,prior_length=prior_length,prior_uncertainty=.3)
    result.update(method='same_scene_vehicle_stereo',source_ply_sha256=source_sha256,confidence='medium',reference_kind='passenger_vehicle_category_prior',
                  evidence_coverage={'independent_vehicles':len(objects),'multi_view_vehicles':sum(x['distinct_views']>=2 for x in objects),
                                     'single_view_vehicles':sum(x['distinct_views']==1 for x in objects),'total_measurements':len(measurements)},
                  limitations=['Vehicle length is a category prior, not measured vehicle CAD','References are clustered in one parking area',
                               'Any single-view reference is explicitly counted; systematic renderer/stereo errors remain'])
    return result
