"""Explicit source/world frames and measurable SI import invariants."""
import numpy as np
from .alignment import SceneAlignment
from .geometry import quaternion_matrix


def environment_alignment(cfg):
    q=np.asarray(cfg.get('scene_orientation',[.70710678,-.70710678,0,0]),float)
    if q.shape!=(4,) or not np.isfinite(q).all() or not np.isclose(np.linalg.norm(q),1,atol=1e-6):
        raise ValueError('scene orientation must be a unit wxyz quaternion')
    return SceneAlignment.from_dict({'scale':cfg.get('scene_scale',1.),'rotation':quaternion_matrix(q),
        'translation':cfg.get('scene_translation',[0,0,0])})


def validate_contract(cfg):
    environment_alignment(cfg)
    frames=cfg.get('coordinate_frames',{})
    for key in ('terrain','obstacles'):
        if frames.get(key,'world') not in ('source','world'):raise ValueError('unknown '+key+' coordinate frame')
    if frames.get('visual','source')!='source' or frames.get('navigation','world')!='world':
        raise ValueError('visual must be in source frame and navigation must be baked in world frame')
    material=cfg.get('physics_material',{'static_friction':.8,'dynamic_friction':.65,'restitution':0.})
    values=[float(material[k]) for k in ('static_friction','dynamic_friction','restitution')]
    if not np.isfinite(values).all() or min(values)<0 or values[2]>1:raise ValueError('invalid physical material')
    return True


def static_points(points,cfg,layer):
    validate_contract(cfg)
    return environment_alignment(cfg).transform(points) if cfg.get('coordinate_frames',{}).get(layer,'world')=='source' else np.asarray(points)


def metric_status(cfg):
    # Status is never inferred from stage metadata, source bounding boxes,
    # a successful contact test, or a category-size prior.
    evidence=cfg.get('scale_evidence',{})
    verified=bool(evidence.get('metric_calibrated') and evidence.get('status')=='VERIFIED_METRIC_SCALE'
        and evidence.get('source_ply_sha256')==cfg.get('source_ply_sha256')
        and evidence.get('independent_checks_passed',0)>=2 and evidence.get('reference_provenance'))
    return 'VERIFIED_METRIC_SCALE' if verified else 'UNVERIFIED_METRIC_SCALE'
