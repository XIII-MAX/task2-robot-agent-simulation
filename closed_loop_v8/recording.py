"""Record rendered frames and matching state from the same simulation instant."""
import json
from pathlib import Path
import numpy as np
from PIL import Image


class Recorder:
    def __init__(self,output,mode):
        if mode not in ('live','mock','rule_fallback','prepared'):raise ValueError('invalid recording mode')
        self.output=Path(output);self.output.mkdir(parents=True,exist_ok=True)
        (self.output/'frames').mkdir(exist_ok=True)
        self.mode=mode;self.last_frame=-1;self.last_time=-1
        self.handle=(self.output/'frames.jsonl').open('w',encoding='utf-8')

    def write(self,rgb,metadata,cameras=None):
        frame,sim_time=metadata['frame'],metadata['sim_time']
        if frame<=self.last_frame or sim_time<=self.last_time:raise ValueError('recording order must increase')
        def validate(image):
            image=np.asarray(image)
            if image.ndim!=3 or image.shape[2]!=3 or image.dtype!=np.uint8 or image.mean()<1:
                raise ValueError('invalid or all-black rendered frame')
            return image
        rgb=validate(rgb)
        cameras={a:validate(image) for a,image in (cameras or {}).items()}
        json.dumps(metadata,allow_nan=False)
        filename=f'frames/{frame:06d}.jpg'
        Image.fromarray(rgb).save(self.output/filename,quality=93)
        extra={}
        for agent,image in cameras.items():
            name=f'frames/{agent}_{frame:06d}.jpg';Image.fromarray(image).save(self.output/name,quality=92);extra[agent]=name
        row=dict(metadata,mode=self.mode,image=filename,cameras=extra)
        self.handle.write(json.dumps(row,ensure_ascii=False)+'\n');self.handle.flush()
        self.last_frame,self.last_time=frame,sim_time

    def close(self):self.handle.close()
