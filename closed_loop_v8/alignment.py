"""One explicit Sim(3) for visual assets and baked collision coordinates."""
from dataclasses import dataclass
import json
from pathlib import Path
import numpy as np


@dataclass(frozen=True)
class SceneAlignment:
    scale:float
    rotation:np.ndarray
    translation:np.ndarray
    metric_calibrated:bool=False
    evidence:str=''

    @classmethod
    def from_dict(cls,data):
        s=data['scale'];r=np.asarray(data['rotation'],dtype=float);t=np.asarray(data['translation'],dtype=float)
        if type(s) not in (int,float) or not np.isfinite(s) or s<=0 or r.shape!=(3,3) or t.shape!=(3,) or not np.isfinite(r).all() or not np.isfinite(t).all():
            raise ValueError('invalid Sim(3) parameters')
        if not np.allclose(r.T@r,np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(r),1,atol=1e-6):raise ValueError('alignment rotation must be proper orthonormal')
        if type(data.get('metric_calibrated',False)) is not bool:raise ValueError('invalid metric status')
        return cls(float(s),r,t,data.get('metric_calibrated',False),data.get('evidence',''))

    @classmethod
    def load(cls,path):return cls.from_dict(json.loads(Path(path).read_text(encoding='utf-8-sig')))
    def transform(self,points):return np.asarray(points)@self.rotation.T*self.scale+self.translation
    def inverse(self,points):return (np.asarray(points)-self.translation)@self.rotation/self.scale
    def to_dict(self):return {'scale':self.scale,'rotation':self.rotation.tolist(),'translation':self.translation.tolist(),
        'metric_calibrated':self.metric_calibrated,'evidence':self.evidence,'world_units':'meters','up_axis':'Z'}
