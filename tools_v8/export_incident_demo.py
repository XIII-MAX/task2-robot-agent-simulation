"""Caption and time-compress actual recorded frames after full live-run acceptance."""
import argparse,bisect,json,shutil,subprocess,tempfile
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from tools_v8.verify_incident_run import verify


def ffmpeg_binary():
    installed=shutil.which('ffmpeg')
    if installed:return installed
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except (ImportError,RuntimeError) as exc:raise RuntimeError('FFmpeg unavailable in PATH or bundled imageio_ffmpeg') from exc


def export(recording,output,seconds=100,fps=15):
    if not 5<=seconds<=300 or not 5<=fps<=30:raise ValueError('invalid replay length/fps')
    root=Path(recording).resolve();target=Path(output).resolve()
    acceptance=verify(root) # Refuse to export an incomplete or synthetic-model run.
    if target.exists():raise ValueError('refusing to overwrite an existing video')
    target.parent.mkdir(parents=True,exist_ok=True)
    rows=[json.loads(line) for line in (root/'frames.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()]
    manifest=json.loads((root/'manifest.json').read_text());bounds=manifest['scene']['bounds'];trail_cursor=0;trails={a:[] for a in manifest['robots']}
    times=[row['sim_time'] for row in rows];events=[json.loads(line) for line in (root/'events.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()]
    decisions=sorted((e for e in events if e['event']=='agent_decision_received'),key=lambda e:e['sim_time']);decision_times=[e['sim_time'] for e in decisions]
    summary=json.loads((root/'summary.json').read_text());inspection=summary['objects'][summary['incident_mission']['incident']['id']]['evidence']
    names=['incident_injected','incident_detected','incident_assigned','incident_verified','incident_contained','patrol_resumed','mission_completed']
    # Give actual incident events more screen time; accelerate the long sweep.
    windows=[(max(times[0],e['sim_time']-2),min(times[-1],e['sim_time']+4)) for e in events if e['event'] in names]
    baseline=np.linspace(times[0],times[-1],int(seconds*fps*.55));detail=np.concatenate([np.linspace(a,b,max(2,int(seconds*fps*.45/max(1,len(windows))))) for a,b in windows]) if windows else np.array([])
    samples=np.sort(np.r_[baseline,detail]);samples=np.interp(np.linspace(0,len(samples)-1,seconds*fps),np.arange(len(samples)),samples)
    fonts=[Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'),Path('C:/Windows/Fonts/msyh.ttc')]
    font_path=next((str(p) for p in fonts if p.exists()),None)
    if font_path is None:raise ValueError('CJK font unavailable; refusing an unreadable annotated export')
    font=lambda size:ImageFont.truetype(font_path,size) if font_path else ImageFont.load_default()
    title_font=font(30);text_font=font(20);small=font(16)
    phases={'surveying':'全场协同巡检','reporting':'异常发现与上报','responding':'Agent分派地面响应','isolating':'现场证据复核','resuming':'标记隔离并恢复巡检','completed':'全场巡检与异常闭环完成'}
    source_files=set()
    with tempfile.TemporaryDirectory(prefix='task2_incident_film_',dir=target.parent) as temporary:
        folder=Path(temporary)
        for number,t in enumerate(samples):
            row=rows[max(0,bisect.bisect_right(times,float(t))-1)];path=(root/row['image']).resolve()
            if not path.is_relative_to(root):raise ValueError('recorded image path outside recording')
            source_files.add(str(path));scene=Image.open(path).convert('RGB').resize((1280,720));canvas=Image.new('RGB',(1280,900),'#f3f6f3');canvas.paste(scene,(0,84));draw=ImageDraw.Draw(canvas)
            mission=row.get('incident_mission') or {};obj=mission.get('incident') or {}
            recorded_phase='completed' if any(e.get('event')=='incident_mission_completed' and e.get('phase')=='completed' for e in mission.get('timeline',[])) else mission.get('phase')
            phase=phases.get(recorded_phase,'任务实录')
            draw.text((24,15),'scene_002 · 全场巡检与异常处置',font=title_font,fill='#173b30')
            draw.text((24,54),'真实Isaac仿真帧剪辑 · 变速回放 · 时间与状态对应原始记录',font=small,fill='#5e7367')
            draw.rectangle((0,804,1280,900),fill='#ffffff');draw.text((24,815),phase+'  |  仿真 '+format(row['sim_time'],'.1f')+' s',font=text_font,fill='#007b68')
            coverage=row.get('patrol',{}).get('coverage') or {};parts=[]
            for kind,label in [('ground','地面可达分区'),('aerial','全场空中包络')]:
                if kind in coverage:parts.append(label+' '+format(coverage[kind]['fraction']*100,'.1f')+'%')
            draw.text((24,849),'名义足迹：'+' / '.join(parts),font=small,fill='#405c4d')
            detail_text=(obj.get('detected_by','尚未发现')+'发现 → '+obj.get('assigned_actor','待Agent分派')+'响应') if obj.get('detected_by') else '异常未预置给Agent；等待实际模拟传感器发现'
            if obj.get('status')=='contained':detail_text='异常已标记隔离，等待人工处理；未修复或搬走'
            draw.text((650,815),detail_text,font=small,fill='#85532a')
            draw.text((650,849),'观测：模拟语义标签 + PhysX视线查询；非视觉模型识别',font=small,fill='#5e7367')
            decision_index=bisect.bisect_right(decision_times,row['sim_time'])-1
            if decision_index>=0:
                decision=decisions[decision_index];caption='最近公开决策 '+decision['agent_id']+' · '+format(decision['sim_time'],'.1f')+'s：'+decision.get('explanation','')
                draw.text((24,875),caption[:76],font=small,fill='#354f43')
            verified_at=obj.get('verified_at')
            if verified_at is not None and verified_at<=row['sim_time']<=obj.get('resumed_at',verified_at+8)+4:
                evidence_path=Path(inspection['rgb_path']);source_files.add(str(evidence_path))
                draw.rectangle((20,100,476,390),fill='#ffffff',outline='#9cbaaa',width=2)
                canvas.paste(Image.open(evidence_path).convert('RGB').resize((448,252)),(24,134))
                draw.text((30,105),obj.get('assigned_actor','响应者')+'原生RGB取证 · 取证时刻 '+format(verified_at,'.1f')+'s',font=small,fill='#244a3a')
            while trail_cursor<len(rows) and rows[trail_cursor]['sim_time']<=row['sim_time']:
                if trail_cursor%5==0:
                    for a,state in rows[trail_cursor]['agents'].items():trails[a].append(state['position'][:2])
                trail_cursor+=1
            mx,my,mw,mh=946,100,310,240
            draw.rounded_rectangle((mx,my,mx+mw,my+mh),radius=6,fill='#ffffff',outline='#9cbaaa')
            draw.text((mx+10,my+7),'全场轨迹 · 实际位置',font=small,fill='#244a3a')
            progress=row.get('patrol',{});draw.text((mx+215,my+7),str(progress.get('visited',0))+'/'+str(progress.get('total',0)),font=small,fill='#244a3a')
            def project(p):return (mx+12+(p[0]-bounds[0])/(bounds[1]-bounds[0])*(mw-24),my+mh-12-(p[1]-bounds[2])/(bounds[3]-bounds[2])*(mh-42))
            for a,points in trails.items():
                color='#354fa2' if a.startswith('U') else '#007b68'
                if len(points)>1:draw.line([project(p) for p in points],fill=color,width=1)
                p=project(row['agents'][a]['position']);draw.ellipse((p[0]-3,p[1]-3,p[0]+3,p[1]+3),fill=color)
                draw.text((p[0]+4,p[1]-8),a,font=small,fill=color)
            if obj.get('position'):
                p=project(obj['position']);draw.rectangle((p[0]-4,p[1]-4,p[0]+4,p[1]+4),outline='#c44236',width=2)
            canvas.save(folder/f'{number:06}.jpg',quality=92)
        subprocess.run([ffmpeg_binary(),'-y','-hide_banner','-loglevel','error','-framerate',str(fps),'-i',str(folder/'%06d.jpg'),
                        '-c:v','libx264','-preset','fast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(target)],check=True)
    report={'video':str(target),'seconds':seconds,'fps':fps,'source_recording':str(root),'unique_native_source_frames':len(source_files),
            'source_sim_seconds':[times[0],times[-1]],'editing':'variable-rate native scene replay with time-correct data annotations; no synthesized scene or robot pose changes',
            'acceptance':acceptance}
    target.with_suffix('.json').write_text(json.dumps(report,indent=2));return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--recording',required=True);p.add_argument('--output',required=True);p.add_argument('--seconds',type=int,default=100)
    a=p.parse_args();print(json.dumps(export(a.recording,a.output,a.seconds)),flush=True)
