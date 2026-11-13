"""Compose only recorded simulator views; never reconstruct robot trajectories."""
import argparse
import colorsys
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
from PIL import Image,ImageDraw,ImageFont
import numpy as np
from closed_loop_v8.geometry import camera_quaternion,quaternion_matrix
from closed_loop_v8.presentation import ControlTimeline


def render(run_dir,output,font_path=None):
    run=Path(run_dir);out=Path(output);out.parent.mkdir(parents=True,exist_ok=True)
    manifest=json.loads((run/'manifest.json').read_text());cfg=manifest['scene']
    summary=json.loads((run/'summary.json').read_text())
    certified_live=manifest.get('model_live_verified') is True and summary.get('model_live_verified') is True and not (run/'failure.json').exists()
    rows=[json.loads(s) for s in (run/'frames.jsonl').read_text().splitlines()]
    events=[json.loads(s) for s in (run/'events.jsonl').read_text().splitlines()]
    timeline=ControlTimeline(manifest['robots'],events,manifest.get('tasks'))
    if not rows:raise ValueError('no actual recorded frames')
    default='/home/dataset-assist-0/runtime/video-tools/msyh.ttc'
    font_path=font_path or default
    fonts={size:ImageFont.truetype(font_path,size) for size in (15,17,18,20,22,24,30,36)}
    ffmpeg=shutil.which('ffmpeg')
    if ffmpeg is None:
        sys.path.insert(0,'/home/dataset-assist-0/runtime/video-tools/python')
        import imageio_ffmpeg
        ffmpeg=imageio_ffmpeg.get_ffmpeg_exe()
    fps=15
    command=[ffmpeg,'-hide_banner','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080',
             '-r',str(fps),'-i','-','-an','-r','30','-c:v','libx264','-preset','medium','-crf','19','-pix_fmt','yuv420p','-movflags','+faststart',str(out)]
    encoder=subprocess.Popen(command,stdin=subprocess.PIPE)
    colors={'G1':(63,200,208),'G2':(117,211,160),'U1':(255,195,78),'U2':(163,155,255)}
    for i,a in enumerate(manifest['robots']):
        colors.setdefault(a,tuple(round(c*255) for c in colorsys.hsv_to_rgb((i*.618033989)%1,.55,.95)))
    ground_count=sum(a.startswith('G') for a in manifest['robots']);air_count=len(manifest['robots'])-ground_count
    lead=min((a for a in manifest['robots'] if a.startswith('G')),key=lambda a:math.dist(cfg['sectors'][a][:2],cfg['object_position'][:2]))
    eye=np.array(cfg['camera_eye']);r=quaternion_matrix(camera_quaternion(eye,cfg['camera_target']))
    source_w,source_h=cfg.get('resolution',[1280,720]);fit=min(1320/source_w,742/source_h)
    view_w,view_h=round(source_w*fit),round(source_h*fit)
    view_x,view_y=24+(1320-view_w)//2,118+(742-view_h)//2
    def project(p):
        local=r.T@(np.array(p)-eye);depth=-local[2]
        if depth<=0:return None
        return view_x+view_w/2+local[0]/depth*(view_w*18/20.955),view_y+view_h/2-local[1]/depth*(view_w*18/20.955)
    phase_times={}
    for event in events:
        t=event.get('sim_time',0)
        if event['event']=='target_observed':phase_times.setdefault('发现目标',t)
        if event['event']=='action_result' and event.get('status')=='succeeded':
            name=event['skill']
            if name=='verify':phase_times.setdefault('现场复核',t)
            if name=='mark_safe':phase_times.setdefault('标记安全',t)
        if event['event']=='skill_requested' and event['skill']=='verify' and event['result'].get('status')=='running':
            phase_times.setdefault('接近目标',t)
    preview=[]
    try:
        for index,row in enumerate(rows):
            t=row['sim_time'];canvas=Image.new('RGB',(1920,1080),(9,15,23));d=ImageDraw.Draw(canvas)
            def text(x,y,s,size=20,color=(220,230,240)):d.text((x,y),s,font=fonts[size],fill=color)
            def panel(box,fill=(16,26,38),outline=(39,55,72),radius=14):d.rounded_rectangle(box,radius=radius,fill=fill,outline=outline,width=1)
            text(28,22,'多机器人 Agent · 分区巡检与协作复核',30)
            scene_label='全场景地表网格 + 3DGS' if cfg.get('surface_representation','').startswith('full_scene') else '局部共用网格 + 外围3DGS' if cfg.get('terrain_visible') else '真实3DGS场景'
            mission=manifest.get('mission','未记录任务原文')
            text(30,67,'实际任务：'+mission[:67]+('…' if len(mission)>67 else ''),18,(168,190,210))
            text(30,94,f"{cfg.get('scene_id','scene')}  ·  {scene_label}  ·  {ground_count} 地面 + {air_count} 空中",15,(142,163,183))
            mode=row['mode'];label={'rule_fallback':'规则策略运行 · 未调用模型 API','mock':'MOCK 模型 · 测试运行','live':'真实模型决策运行' if certified_live else 'LIVE 请求模式 · 模型闭环未通过验收'}[mode]
            green=mode=='live' and certified_live
            panel((1344,27,1894,78),fill=(14,49,38) if green else (53,38,16),outline=(107,80,31))
            text(1365,38,label,20,(109,225,172) if green else (255,206,112))
            profiles=manifest.get('model_profiles',{})
            names=sorted({{'deepseek':'DeepSeek','kimi':'Kimi','generic':'自定义兼容服务'}.get(p['provider'],p['provider']) for p in profiles.values() if p})
            text(1348,86,('模型服务：'+' · '.join(names))[:60] if names else '模型适配：DeepSeek / Kimi（当前未调用）',15,(142,163,183))
            main=Image.open(run/row['image']).convert('RGB').resize((view_w,view_h),Image.Resampling.LANCZOS);canvas.paste(main,(view_x,view_y))
            d=ImageDraw.Draw(canvas)
            occupied=[]
            for a,state in row['agents'].items():
                uv=project(state['position'])
                if uv and 45<uv[0]<1320 and 150<uv[1]<835:
                    x,y=uv
                    offsets=sorted(((dx*58,dy*34) for dx in range(-5,6) for dy in range(-5,6)),key=lambda p:p[0]**2+p[1]**2)
                    for dx,dy in offsets:
                        label_x=x-20+dx;label_y=y-52+dy;box=(label_x,label_y,label_x+49,label_y+28)
                        if box[0]<view_x+8 or box[2]>view_x+view_w-8 or box[1]<view_y+8 or box[3]>view_y+view_h-8:continue
                        if not any(box[0]<b[2]+4 and box[2]>b[0]-4 and box[1]<b[3]+3 and box[3]>b[1]-3 for b in occupied):break
                    occupied.append(box);d.line((x,y,label_x+24,label_y+28),fill=colors[a],width=2)
                    d.rounded_rectangle(box,radius=5,fill=(12,22,32),outline=colors[a]);text(label_x+8,label_y-1,a,18,colors[a])
            # Small calibrated-time overlay, with no synthetic motion or sprites.
            panel((43,137,320,180),fill=(12,22,32));text(57,144,f'仿真时间  {t:05.1f} s',20)
            for a,y,title in [('G1',118,'Carter · 地面跟随镜头'),('U1',463,'Crazyflie · 无人机外部跟拍')]:
                panel((1368,y,1896,y+324));text(1387,y+10,f'{a}  {title}',20,colors[a])
                image=Image.open(run/row['cameras'][a]).convert('RGB').resize((504,283),Image.Resampling.LANCZOS)
                canvas.paste(image,(1380,y+39));d=ImageDraw.Draw(canvas)
            control=timeline.at(t)
            text(30,881,'实际接收任务与执行反馈',22)
            explanation=row.get('explanations',{}).get(lead,'')
            explanation=explanation.replace('RULE FALLBACK:','规则策略：').replace('navigate','前往任务点').replace('mark_safe','标记安全').replace('verify','现场复核')
            skill_names={'navigate':'导航','verify':'现场复核','mark_safe':'标记安全','stop':'停止保持'}
            status_names={'running':'执行中','succeeded':'成功','failed':'失败','rejected':'拒绝'}
            for j,a in enumerate(manifest['robots']):
                col=j//5;line=j%5;x=30+col*660;y=917+line*20;s=control[a];action=s.get('action') or {}
                wp=(s.get('task') or {}).get('waypoint',[])
                task=('地面巡检' if a.startswith('G') else '空中巡查')+' '+','.join(f'{v:.1f}' for v in wp[:2]) if s['received'] else '等待接收任务'
                feedback='模型决策中' if s['pending'] else skill_names.get(action.get('skill'),'已接收')+' '+status_names.get(action.get('status'),'')
                text(x,y,a,15,colors[a]);text(x+42,y,task,15,(168,190,210));text(x+350,y,feedback,15)
            panel((1368,810,1896,1010));text(1388,821,lead+' · Agent 控制链',22)
            s=control[lead];action=s.get('action') or {};decision=s.get('decision') or {};task=s.get('task') or {}
            instruction=task.get('instruction','等待任务')
            text(1388,857,'收到：'+instruction[:28],15,(168,190,210))
            note=decision.get('explanation','等待真实模型响应').replace('\n',' ')
            text(1388,883,'模型：'+note[:28],15,(63,200,208))
            if len(note)>28:text(1388,906,note[28:57]+('…' if len(note)>57 else ''),15,(63,200,208))
            text(1388,936,'工具：'+skill_names.get(action.get('skill'),'尚未发出动作')+' · '+status_names.get(action.get('status'),''),17)
            if decision.get('model_receipt'):text(1388,970,f"真实模型响应 · 仿真 {decision['sim_time']:.1f}s",15,(116,207,174))
            text(30,1030,'画面、位姿与动作反馈均来自同一次仿真记录',17,(128,150,170))
            footer='尺度自动估计（未实测） · 地表显示/碰撞共用 · 障碍为代理' if cfg.get('terrain_visible') else '场景尺度为演示估计 · 碰撞使用近似代理 · 本演示不含人员搬运'
            text(1210,1030,footer,15,(128,150,170))
            encoder.stdin.write(canvas.tobytes())
            if index in {0,len(rows)//4,len(rows)//2,len(rows)*3//4,len(rows)-1}:canvas.save(out.with_name(out.stem+f'_frame_{index:04d}.jpg'),quality=95)
            if index%max(1,len(rows)//100)==0:preview.append(canvas.resize((768,432),Image.Resampling.LANCZOS))
        encoder.stdin.close()
        if encoder.wait()!=0:raise RuntimeError('video encoder failed')
    except BaseException:
        encoder.kill();encoder.wait();raise
    if preview:preview[0].save(out.with_suffix('.gif'),save_all=True,append_images=preview[1:],duration=max(80,int(1000*len(rows)/fps/len(preview))),loop=0,optimize=True)
    report={'video':str(out),'mode':manifest['mode'],'recorded_frames':len(rows),'fps':30,'simulation_sample_fps':fps,'duration':len(rows)/fps,
            'source':str(run),'synthetic_robot_frames':False,'source_frame_ids':[rows[0]['frame'],rows[-1]['frame']]}
    out.with_suffix('.json').write_text(json.dumps(report,indent=2));print('VIDEO_EXPORTED',json.dumps(report),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--output',required=True);p.add_argument('--font')
    a=p.parse_args();render(a.run,a.output,a.font)
