"""Compose a truthful, time-aligned film from accepted native scene/camera frames."""
import argparse,bisect,json,subprocess,tempfile
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from tools_v8.verify_cooperation_run import verify
from tools_v8.export_incident_demo import ffmpeg_binary

PHASES={'searching':'搜索移动目标','bidding':'目标已锁定 · 邻域报价','locking':'发现目标 · 空中连续锁定','forming':'模型协商 · 四成员物理就位','holding':'空地联合动态围控','reforming':'观测断链 · 暂停并重新组队','paused':'观测过期 · 联合暂停','completed':'换机接管后，联合任务完成'}
ROLE_NAMES={'tracker':'持续跟踪','blocker_0':'东侧围控','blocker_1':'西北围控','blocker_2':'西南围控'}

def export(root,output,seconds=75,fps=15):
    root=Path(root).resolve();output=Path(output).resolve();acceptance=verify(root,live=True)
    if output.exists():raise ValueError('video already exists')
    output.parent.mkdir(parents=True,exist_ok=True)
    rows=[json.loads(l) for l in (root/'frames.jsonl').read_text(encoding='utf-8').splitlines() if l.strip()];times=[r['sim_time'] for r in rows]
    cfg=json.loads((root/'manifest.json').read_text())['scene'];center=cfg['cooperation']['arena']['center'];events=[json.loads(l) for l in (root/'events.jsonl').read_text(encoding='utf-8').splitlines() if l.strip()]
    factory=bool(cfg['cooperation'].get('exploration',{}).get('factory_ground'))
    road_corridors=json.loads(Path(cfg['road_proxy_report']).read_text())['corridor_source']['corridors'] if factory else []
    decisions=[e for e in events if e.get('event')=='agent_decision_received'];decision_times=[e['sim_time'] for e in decisions]
    fonts=[Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'),Path('C:/Windows/Fonts/msyh.ttc')];font_path=next((p for p in fonts if p.is_file()),None)
    if font_path is None:raise ValueError('CJK font required')
    font=lambda n:ImageFont.truetype(str(font_path),n);title=font(32);body=font(23);small=font(19);tiny=font(16);sources=set();used_rows=set()
    with tempfile.TemporaryDirectory(prefix='joint_film_',dir=output.parent) as temporary:
        folder=Path(temporary)
        windows=[(max(times[0],e['sim_time']-2),min(times[-1],e['sim_time']+3)) for e in events if e.get('event') in ('wide_search_target_discovered','wide_search_air_lock','cooperation_first_joint_hold','cooperation_observation_fault_injected','cooperation_mission_completed')]
        count=(seconds-3)*fps;base=np.linspace(times[0],times[-1],max(2,int(count*.65)));detail=np.concatenate([np.linspace(a,b,max(2,int(count*.35/max(1,len(windows))))) for a,b in windows]) if windows else np.array([])
        weighted=np.sort(np.r_[base,detail]);samples=np.r_[np.interp(np.linspace(0,len(weighted)-1,count),np.arange(len(weighted)),weighted),np.repeat(times[-1],3*fps)]
        for number,t in enumerate(samples):
            row=rows[max(0,bisect.bisect_right(times,float(t))-1)];used_rows.add(row['frame']);state=row['public_state'];joint=row['cooperation_mission'];members=joint.get('roles',{});metrics=joint.get('metrics',{});phase=joint.get('phase','searching');now=row['sim_time']
            approach_distances={a:float(np.linalg.norm(np.array(row['agents'][a]['position'][:2])-joint['target']['position'][:2])) for r,a in members.items() if r!='tracker'} if joint.get('target') else {}
            phase_label='三车跨区响应 · 沿道路集合' if factory and phase=='forming' and max(approach_distances.values(),default=0)>20 else PHASES.get(phase,phase)
            canvas=Image.new('RGB',(1920,1080),'#f1f6f3');d=ImageDraw.Draw(canvas)
            d.text((24,14),'scene_002 · 全厂区联合搜索—无人机锁定—多车跨区围控' if factory else 'scene_002 · 全清晰核心区搜索—空中复核—联合围控' if cfg['cooperation'].get('exploration',{}).get('clear_core') else 'scene_002 · 广域搜索—空中锁定—联合围控' if cfg['cooperation'].get('exploration') else '空地紧耦合协作 · 搜索与动态围控',font=title,fill='#173b30');d.text((24,60),'真实 DeepSeek + Isaac PhysX / 原生画面变速回放 / 仿真 '+format(now,'.1f')+' s',font=small,fill='#537267')
            d.rounded_rectangle((1275,20,1896,88),radius=10,fill='#fff');d.text((1295,36),phase_label,font=body,fill='#007b68')
            path=(root/row['image']).resolve()
            if not path.is_relative_to(root):raise ValueError('image escaped recording')
            sources.add(str(path));canvas.paste(Image.open(path).convert('RGB').resize((1250,703)),(24,110))
            camera=row.get('camera',{});eye=np.array(camera.get('eye',cfg['camera_eye']));target=np.array(camera.get('target',cfg['camera_target']));forward=target-eye;forward/=np.linalg.norm(forward);right=np.cross(forward,[0,0,1]);right/=np.linalg.norm(right);up=np.cross(right,forward)
            def projection(p):
                v=np.array(p)-eye;z=v@forward
                return (24+625+(v@right)/z*1250*18/20.955,110+351.5-(v@up)/z*1250*18/20.955) if z>0 else None
            # Keep projected paths and labels inside the native overview pane.
            page_draw=d;projection_layer=Image.new('RGBA',canvas.size);d=ImageDraw.Draw(projection_layer)
            vertices=[]
            for role in ('blocker_0','blocker_1','blocker_2'):
                if members.get(role):vertices.append(projection(row['agents'][members[role]]['position']))
            if len(vertices)==3 and all(vertices):d.line(vertices+[vertices[0]],fill='#008477' if metrics.get('enclosed') else '#bf721d',width=3)
            for a,s in row['agents'].items():
                if not a.startswith('G'):continue
                p=projection(s['position']);role=next((r for r,v in members.items() if v==a),None)
                if p and 24<p[0]<1274 and 110<p[1]<813:
                    actor_state=state['actors'][a]['cooperation'];label=a+' '+(ROLE_NAMES.get(role,'暂停' if actor_state['phase']=='paused' else '搜索' if actor_state.get('search',{}).get('goal') and (factory or not actor_state.get('known_target')) else '后备'))
                    if factory and a in approach_distances and approach_distances[a]>20:label+=' 距目标'+str(round(approach_distances[a]))
                    box=d.textbbox((0,0),label,font=tiny);w=box[2]+14;d.rectangle((p[0]-w/2,p[1]-38,p[0]+w/2,p[1]-13),fill='#fff');d.text((p[0]-w/2+7,p[1]-38),label,font=tiny,fill='#006b60')
            if joint.get('target'):
                p=projection(joint['target']['position'])
                if p:d.text((p[0]+12,p[1]-15),'T1 移动载荷',font=small,fill='#aa3f2f')
            clipped=projection_layer.crop((24,110,1274,813));canvas.paste(clipped,(24,110),clipped);d=page_draw
            d.rounded_rectangle((1300,110,1896,490),radius=10,fill='#fff');tracked=next(iter(row.get('cameras',{})),None)
            d.text((1320,123),(tracked or '机器人')+' 原生传感器RGB · 同一仿真时刻',font=small,fill='#354fa2')
            if tracked:
                p=(root/row['cameras'][tracked]).resolve()
                if not p.is_relative_to(root):raise ValueError('camera path escaped recording')
                sources.add(str(p));canvas.paste(Image.open(p).convert('RGB').resize((560,315)),(1320,160))
            d.rounded_rectangle((1300,510,1896,1056),radius=10,fill='#fff');d.text((1320,523),'联合角色与真实位置（XY 投影）',font=small,fill='#173b30')
            wide=cfg['cooperation'].get('exploration');search=row.get('search_mission') or {}
            if wide:
                bounds=wide['mission_bounds']
                def map_point(p):return (1332+(p[0]-bounds[0])/(bounds[1]-bounds[0])*528,980-(p[1]-bounds[2])/(bounds[3]-bounds[2])*390)
                core=wide.get('clear_core')
                if core:
                    for tile in core['tiles']:
                        b=tile['bounds'];a=map_point([b[0],b[2]]);z=map_point([b[1],b[3]]);d.rectangle((a[0],z[1],z[0],a[1]),fill='#edf5ef',outline='#c2d6c8',width=1)
                for corridor in road_corridors:
                    # This is the explicitly modeled road footprint, never a
                    # filled ground bounding box or an invented robot trace.
                    points=[map_point(p) for p in corridor['points']];width=max(2,round(corridor['width']/(bounds[1]-bounds[0])*528))
                    d.line(points,fill='#b9cfc6',width=width,joint='curve')
                for a,trail in search.get('trails',{}).items():
                    if len(trail)>1:d.line([map_point(p) for p in trail],fill='#c0d6ce' if a.startswith('G') else '#c3ccef',width=2)
                for sector in search.get('sectors',[]):
                    p=map_point(sector['position']);visited=sector['id'] in search.get('visited',{});d.ellipse((p[0]-3,p[1]-3,p[0]+3,p[1]+3),fill='#8fc8af' if visited else '#e3e9f4')
            else:
                def map_point(p):return (1590+(p[0]-center[0])*45,790-(p[1]-center[1])*45)
            if joint.get('target'):
                p=map_point(joint['target']['position']);d.rectangle((p[0]-5,p[1]-5,p[0]+5,p[1]+5),fill='#bb4433');d.text((p[0]+8,p[1]),'T1',font=tiny,fill='#bb4433')
            for a,s in row['agents'].items():
                p=map_point(s['position']);color='#354fa2' if a.startswith('U') else '#007b68';d.ellipse((p[0]-4,p[1]-4,p[0]+4,p[1]+4),fill=color);offset=12 if a.startswith('U') else -23;
                if not wide or phase in ('searching','locking','bidding') or a in members.values():d.text((p[0]+6,p[1]+offset),a,font=tiny,fill=color)
            d.text((1320,1017),('实际访问 '+str(search.get('visited_count',0))+'/'+str(search.get('total',len(wide['sectors'])))+' 区 · '+('代理道路 / ' if factory else '')+'XY实际轨迹') if wide else 'UAV 高空安全带；俯视图只显示 XY 投影',font=tiny,fill='#587267')
            d.rounded_rectangle((24,833,1274,1056),radius=10,fill='#fff');contract=joint.get('proposal');d.text((44,845),'合同 '+(contract['id'] if contract else '联合暂停，等待新合同' if phase in ('paused','reforming') else '等待发现与报价'),font=body,fill='#173b30')
            role_text=' / '.join(a+' '+ROLE_NAMES[r] for r,a in members.items());d.text((44,886),role_text or ('各自模型选择未知搜索区 · 实际访问 '+str(search.get('visited_count',0))+' 区' if wide else '10 个物理实体 / 10 个独立逻辑 Agent'),font=small,fill='#007b68')
            age=[state['actors'][a]['cooperation']['tracker_age'] for a in members.values() if state['actors'][a]['cooperation']['tracker_age'] is not None]
            text='观测年龄 '+(format(max(age),'.2f')+'s' if age else '无有效数据')+'   连续联合 '+format(metrics.get('hold_seconds',0),'.1f')+'/10s   窗口位移 '+format(metrics.get('hold_displacement',0),'.2f')+'m'
            d.text((44,923),text,font=small,fill='#aa5d20' if phase=='reforming' else '#466457')
            i=bisect.bisect_right(decision_times,now)-1
            if i>=0:
                e=decisions[i];d.text((44,960),'模型公开动作 '+e['agent_id']+' @'+format(e['sim_time'],'.1f')+'s：'+e.get('explanation','')[:40],font=tiny,fill='#466457')
            d.text((44,1000),'道路为推断的仿真代理；绝对米制未实测。原生视锥/PhysX+语义，非VLM；几何围控，非抓取。' if factory else '原生视锥/PhysX视线+仿真语义；非VLM。几何围控，非抓取/密封围栏。绝对米制未实测。',font=tiny,fill='#657b70')
            canvas.save(folder/f'{number:06d}.jpg',quality=93)
        subprocess.run([ffmpeg_binary(),'-y','-hide_banner','-loglevel','error','-framerate',str(fps),'-i',str(folder/'%06d.jpg'),'-c:v','libx264','-preset','fast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(output)],check=True)
    report={'video':str(output),'seconds':seconds,'fps':fps,'source_recording':str(root),'native_source_files':len(sources),'recorded_instants_used':len(used_rows),'editing':'time-aligned native overview and native tracker RGB with measured data annotations; no synthesized scene or pose animation','acceptance':acceptance}
    output.with_suffix('.json').write_text(json.dumps(report,indent=2));return report

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--recording',required=True);p.add_argument('--output',required=True);p.add_argument('--seconds',type=int,default=75);a=p.parse_args();print(json.dumps(export(a.recording,a.output,a.seconds)),flush=True)
