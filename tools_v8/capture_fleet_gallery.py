"""Static inspection portraits of every actual articulation in the scene."""
import argparse
import json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from closed_loop_v8.isaac_adapter import IsaacAdapter
from closed_loop_v8.geometry import camera_quaternion


def run(config,output,font):
    cfg=json.loads(Path(config).read_text());out=Path(output);out.mkdir(parents=True,exist_ok=False)
    cfg.update(resolution=[640,360],follow_camera_agents=[])
    adapter=IsaacAdapter(cfg,out)
    try:
        states={a:adapter.state(a) for a in adapter.robots};portraits={}
        for actor,state in states.items():
            p=np.array(state['position']);ground=state['kind']=='ground'
            eye=p+([-1.3,-1.3,.9] if ground else [.25,-.32,.18]);target=p+[0,0,.15 if ground else .01]
            adapter.camera.set_world_pose(position=eye,orientation=camera_quaternion(eye,target),camera_axes='usd')
            for _ in range(6):adapter.world.render()
            name=actor+'.png';adapter.capture(out/name);portraits[actor]=name
        count=len(states);cols=min(5,count);rows=int(np.ceil(count/cols));sheet=Image.new('RGB',(cols*384,rows*260+56),(10,18,28));draw=ImageDraw.Draw(sheet)
        title=ImageFont.truetype(font,24);label=ImageFont.truetype(font,19);small=ImageFont.truetype(font,14)
        draw.text((18,12),f"{cfg['scene_id']} · {count} 台真实机器人实体 · 出生状态检查",font=title,fill=(230,240,250))
        for i,(actor,state) in enumerate(states.items()):
            x=i%cols*384;y=i//cols*260+56;image=Image.open(out/portraits[actor]).convert('RGB').resize((380,214),Image.Resampling.LANCZOS);sheet.paste(image,(x+2,y))
            draw.text((x+10,y+217),actor+'  '+('Carter' if state['kind']=='ground' else 'Crazyflie'),font=label,fill=(132,223,218))
            draw.text((x+10,y+241),'独立物理实体；本图为静态检查，非任务录像',font=small,fill=(155,174,190))
        sheet.save(out/'ten_robot_gallery.jpg',quality=95)
        (out/'gallery_manifest.json').write_text(json.dumps({'scene_id':cfg['scene_id'],'physical_robot_count':count,'source':'Isaac rendered RGB; static spawn inspection','model_calls':0,'states':states,'images':portraits},indent=2))
        print('FLEET_GALLERY_READY',str(out/'ten_robot_gallery.jpg'),flush=True)
    finally:adapter.close()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True);p.add_argument('--font',default='/home/dataset-assist-0/runtime/video-tools/msyh.ttc')
    a=p.parse_args();run(a.config,a.output,a.font)
