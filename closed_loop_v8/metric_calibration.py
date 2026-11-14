"""Fit a source-to-metre Sim(3), then validate held-out measured lengths."""
import numpy as np
from .alignment import SceneAlignment


def fit_metric_calibration(data,source_sha):
    if not source_sha or data.get('source_ply_sha256')!=source_sha:raise ValueError('calibration belongs to another source PLY')
    if not data.get('reference_provenance'):raise ValueError('measured reference provenance required')
    source=np.asarray(data['source_points'],float);world=np.asarray(data['world_points_m'],float)
    if source.ndim!=2 or source.shape[1]!=3 or source.shape!=world.shape or len(source)<3 or not np.isfinite(source).all() or not np.isfinite(world).all():
        raise ValueError('at least three finite paired 3D points required')
    x=source-source.mean(axis=0);y=world-world.mean(axis=0)
    if np.linalg.matrix_rank(x)<2 or np.linalg.matrix_rank(y)<2:raise ValueError('control points must not be collinear')
    u,d,vt=np.linalg.svd(y.T@x/len(x));sign=np.ones(3);sign[-1]=np.linalg.det(u@vt)
    rotation=u@np.diag(sign)@vt;scale=float((d*sign).sum()/(x*x).sum()*len(x))
    translation=world.mean(axis=0)-scale*rotation@source.mean(axis=0)
    transform=SceneAlignment.from_dict({'scale':scale,'rotation':rotation,'translation':translation})
    residual=np.linalg.norm(transform.transform(source)-world,axis=1)
    checks=[];ids=set();pairs=set()
    for check in data.get('independent_lengths',[]):
        identity=check.get('id');p=np.asarray(check['source_endpoints'],float);known=float(check['length_m'])
        if not identity or identity in ids or not check.get('provenance'):raise ValueError('independent references need unique IDs and provenance')
        if p.shape!=(2,3) or not np.isfinite(p).all() or not np.isfinite(known) or known<=0:raise ValueError('invalid independent measured length')
        pair=tuple(sorted(tuple(np.round(endpoint,8)) for endpoint in p))
        if pair in pairs:raise ValueError('same geometric reference repeated with another ID')
        pairs.add(pair)
        # Reject re-labelled training point pairs as independent checks.
        if all(np.min(np.linalg.norm(source-endpoint,axis=1))<1e-8 for endpoint in p):
            raise ValueError('independent check reuses fitted control endpoints')
        measured=float(np.linalg.norm(transform.transform(p)[1]-transform.transform(p)[0]))
        ids.add(identity);checks.append({'id':identity,'measured_m':measured,'reference_m':known,
            'relative_error':abs(measured-known)/known,'provenance':check['provenance']})
    limit=float(data.get('relative_error_limit',.05))
    if not np.isfinite(limit) or not 0<limit<=.05:raise ValueError('independent check limit must be at most 5 percent')
    rms=float(np.sqrt(np.mean(residual**2)));rms_limit=float(data.get('control_rms_limit_m',.02))
    if not np.isfinite(rms_limit) or rms_limit<=0:raise ValueError('invalid control fit error limit')
    passed=rms<=rms_limit and len(checks)>=2 and all(c['relative_error']<=limit for c in checks)
    return {'source_ply_sha256':source_sha,'status':'VERIFIED_METRIC_SCALE' if passed else 'UNVERIFIED_METRIC_SCALE',
        'metric_calibrated':passed,'reference_provenance':data['reference_provenance'],
        'sim3':dict(transform.to_dict(),metric_calibrated=passed,evidence=data['reference_provenance']),
        'fit_rms_m':rms,'fit_max_m':float(residual.max()),'control_rms_limit_m':rms_limit,
        'independent_checks':checks,'independent_checks_passed':sum(c['relative_error']<=limit for c in checks),
        'relative_error_limit':limit,'method':'Umeyama least squares with independent measured length validation',
        'limitation':'least squares does not reject mismatched controls; provenance and correspondences remain input responsibilities'}
