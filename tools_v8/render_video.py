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


def render(run_dir,output,font_path=None):
    run=Path(run_dir);out=Path(output);out.parent.mkdir(parents=True,exist_ok=True)
    manifest=json.loads((run/'manifest.json').read_text());cfg=manifest['scene']
    summary=json.loads((run/'summary.json').read_text())
    certified_live=manifest.get('model_live_verified') is True and summary.get('model_live_verified') is True and not (run/'failure.json').exists()
    rows=[json.loads(s) for s in (run/'frames.jsonl').read_text().splitlines()]
    events=[json.loads(s) for s in (run/'events.jsonl').read_text().splitlines()]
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
            text(28,22,'自主搜索与协作复核',36)
            scene_label='全场景地表网格 + 3DGS' if cfg.get('surface_representation','').startswith('full_scene') else '局部共用网格 + 外围3DGS' if cfg.get('terrain_visible') else '真实3DGS场景'
            text(30,73,f"{cfg.get('scene_id','scene')}  /  {scene_label}  /  {ground_count} 台地面机器人 + {air_count} 台无人机",18,(142,163,183))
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
            text(30,884,'任务进展',24)
            explanation=row.get('explanations',{}).get(lead,'')
            explanation=explanation.replace('RULE FALLBACK:','规则策略：').replace('navigate','前往任务点').replace('mark_safe','标记安全').replace('verify','现场复核')
            if explanation:text(285,890,lead+' 决策说明：'+explanation[:60],17,(142,163,183))
            for j,name in enumerate(('发现目标','接近目标','现场复核','标记安全')):
                x=24+j*336;done=name in phase_times and t>=phase_times[name]
                panel((x,926,x+318,1010),fill=(15,43,38) if done else (17,27,39),outline=(39,102,86) if done else (39,55,72))
                d.ellipse((x+17,945,x+28,956),fill=(79,216,167) if done else (99,114,132))
                text(x+41,937,name,22)
                text(x+41,972,f'{phase_times[name]:.1f}s  已完成' if done else '等待执行',15,(116,207,174) if done else (131,149,168))
            panel((1368,810,1896,1010));text(1388,825,'机器人实时状态',22)
            for j,(a,state) in enumerate(row['agents'].items()):
                p=state['position'];act=row['actions'].get(a,{}).get('skill','保持位置')
                act={'navigate':'导航','verify':'复核','mark_safe':'标记安全'}.get(act,act)
                if len(row['agents'])>5:
                    col=j//5;line=j%5;x=1385+col*255;y=861+line*28
                    text(x,y,a,17,colors[a]);text(x+35,y,f'{p[0]:+.1f}, {p[1]:+.1f}',15,(168,190,210));text(x+175,y,act[:4],15)
                else:
                    text(1388,864+j*32,a,18,colors[a]);text(1440,864+j*32,f'{p[0]:+5.1f}  {p[1]:+5.1f}  {p[2]:+5.1f}',17,(168,190,210));text(1737,864+j*32,act,17)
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
