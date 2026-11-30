'use strict';
const $=id=>document.getElementById(id);
let state=null,selected=null,edited=false,sceneEdited=false,lastRun=null,busy=false,replayAt=null,playing=false,lastTick=performance.now();
let mapView=false;let exploring=false,inspection=null,cameraBusy=false,cameraPending={},cameraGeneration=0,pointer=null;
let inspectionSettle=0,lastInspectionAt=0;
let hardwareView=typeof VideoDecoder==='function',viewDecoder=null,viewCodec='',viewOutput=null,viewTimestamp=0;
let viewReference=null;
let viewDecodeTail=Promise.resolve(),viewSocket=null,viewSocketDisabled=false;
let viewSocketPending={},viewInputFrame=0,viewPaintFrame=0,viewPaintPending=null;
let browserSceneRuntime=null,browserSceneId=null,browserSceneActive=false,browserSceneLoad=null;
let browserActivation=null,browserMotionFrame=0,browserMotionPending={},nativeViewSelected=false;
let browserSettle=0,deferredPanels=false,lastPanelRefresh=0;
let sensorEnabled=true,sensorBusy=false,sensorData=null,sensorKind='rgb',sensorToken=0,lastSensorAt=0,lastMessages='',actorKey='',sceneKey='';
let manualActor=false,followedActor=null;
let laneEvidenceFrame='latest',patrolSensorMode=false;
let archiveView=false;
let launchPending=false;
let renderTail=Promise.resolve();
let lastStatePayload=null,lastExploring=false,drawQueued=false,drawMapsQueued=false;
function visibleCanvas(canvas){const r=canvas.getBoundingClientRect();return !canvas.hidden&&r.width>0&&r.height>0&&r.bottom>0&&r.top<innerHeight&&r.right>0&&r.left<innerWidth}
function canvasContext(canvas,width,height){const ratio=Math.min(devicePixelRatio||1,2),w=Math.round(width*ratio),h=Math.round(height*ratio);if(canvas.width!==w)canvas.width=w;if(canvas.height!==h)canvas.height=h;const c=canvas.getContext('2d');c.setTransform(ratio,0,0,ratio,0,0);c.clearRect(0,0,width,height);c.setLineDash([]);c.lineWidth=1;return c}
function draw(redrawMaps=true){
  if(document.hidden)return;
  drawMapsQueued ||= Boolean(redrawMaps);
  if(drawQueued)return;
  drawQueued=true;
  requestAnimationFrame(()=>{
    const redraw=drawMapsQueued;
    drawQueued=false;drawMapsQueued=false;
    drawNow(redraw);
  });
}
function jointRoleDetail(actor,role){const v=state?.actors[actor]?.cooperation,p=state?.frame?.agents[actor]?.position,target=state?.frame?.cooperation_mission?.target?.position;if(!actor)return '等待报价';if(v?.ready)return '物理到位 ✓';if(role!=='tracker'&&p&&target)return '沿道路集合 · 距目标 '+Math.hypot(p[0]-target[0],p[1]-target[1]).toFixed(0)+' m';return '前往目标并持续复核'}
const roleNames={tracker:'持续跟踪',blocker_0:'围控 · 东侧',blocker_1:'围控 · 西北',blocker_2:'围控 · 西南'};
const names={track_target:'目标跟踪',joint_control:'联合围控',search:'搜索/支援',assign_response:'指派响应',isolate:'隔离标记',navigate:'导航',verify:'现场复核',mark_safe:'标记安全',stop:'保持',communicate:'共享信息'};
Object.assign(names, {deployment:'现场增援',begin_patrol:'前往复核',report_obstruction:'报告堵塞',continue_lane_patrol:'通道循环巡检',
 remove_obstruction:'机械臂清障',report_release:'报告清障完成',verify_lane:'复扫并步行复核',report_passage:'确认通行'});
const maintenanceActor = id => id==='H1'||id==='M1';
const actorLabel = id => ({H1:'人形机器人',M1:'Franka 机械臂'})[id]||(id?.startsWith('U')?'无人机':'地面机器人');
const statuses={running:'执行中',succeeded:'成功',failed:'失败',rejected:'被拒绝',timeout:'超时',canceled:'取消'};
const phases={idle:'就绪',ready:'场景已预热',preparing:'后台预热场景',incomplete:'任务未完成',starting:'准备场景',running:'任务执行中',stopping:'正在停止',stopped:'任务已停止',completed:'任务已完成',failed:'任务未完成'};
const position=p=>p?'('+p.map(v=>Number(v).toFixed(1)).join(', ')+')':'—';
function actorStatus(s){
 if(!state?.replay&&state?.phase==='ready')return '就绪';
 if(!state?.replay&&state?.phase==='stopped')return '已停止';
 if(s?.action?.skill==='continue_lane_patrol'){
 const phase=s.action.reason;if(s.action.status==='failed')return '安全停步';
 return ({patrolling:'通道巡检中',yielding:'通道让行',awaiting_agent:'等待巡检授权'})[phase]||'通道巡检';
}if(s?.action?.reason==='waiting_for_h1_passage_report'&&state?.phase==='running')return '等待 H1 放行';if(s?.cooperation){const v=s.cooperation;if((v.id?.startsWith('U')&&state?.scene?.cooperation?.exploration?.clear_core||v.id?.startsWith('G')&&state?.scene?.cooperation?.exploration?.factory_ground)&&!v.role&&!v.response_candidate&&v.search?.goal&&s.action?.status==='running'&&state?.phase!=='completed')return v.id.startsWith('G')?'道路搜索中':'全域搜索中';if(state?.phase==='completed'&&!state.replay)return v.role?'联合任务完成':'后备待命';return ({awaiting_model:'等待模型',searching:'搜索中',verifying_report:'前往报告位置复核',offering:'报价支援',awaiting_acceptance:'等待模型接受',preparing:'协同就位',synchronizing:'联合确认中',running:'联合执行中',paused:'观测中断 · 暂停',supporting:'后备支援',coordinating:'协商协调'})[v.phase]||v.phase}if(!s?.received)return '等待任务';if(s.error)return '模型响应失败';if(['stopped','failed'].includes(state?.phase)&&!state?.replay&&s.action?.status==='running')return '已中断';if(state?.phase==='incomplete'&&s.action?.status==='running')return '未完成 · 状态冻结';if(s.action?.status==='running')return (names[s.action.skill]||s.action.skill)+'中';if(s.pending)return '模型决策中';return s.action?(names[s.action.skill]||s.action.skill)+' · '+(statuses[s.action.status]||s.action.status):'已接收'}
function setImage(id,url){if(id==='overview')$('viewFrame').hidden=true;const el=$(id);el._wanted=url;if(!url){el.hidden=true;el.removeAttribute('src');el.dataset.source='';return}if(el.dataset.source===url||el._loading)return;function load(){const requested=el._wanted;if(!requested||requested===el.dataset.source)return;el._loading=true;const preload=new Image();preload.onload=()=>{if(el._wanted===requested){el.src=requested;el.dataset.source=requested;el.hidden=id==='sensorImage'?sensorKind!=='rgb':id==='overview'?mapView:false}el._loading=false;if(el._wanted!==requested)load()};preload.onerror=()=>{el._loading=false};preload.src=requested}load()}
function chooseActor(actor,manual=true){if(manual)manualActor=true;if(!state?.actors[actor])return;selected=actor;if($('fleetFilter').value!=='all')$('fleetFilter').value=maintenanceActor(actor)?'maintenance':actor[0];$('selectedRobot').value=actor;sensorToken++;sensorData=null;setImage('sensorImage',null);lastSensorAt=0;renderActors();showActor();renderMessages();renderSensor();if(sensorEnabled)requestSensor();window.atlasRefresh?.()}
function actorHealth(actor) {
 const phase=actor?.cooperation?.phase;
 if (actor?.error || ['failed','timeout','rejected'].includes(actor?.action?.status)) return 'fault';
 if (actor?.action?.skill==='continue_lane_patrol' && ['yielding','awaiting_agent'].includes(actor.action.reason)) return 'waiting';
 if (['ready','stopped','completed'].includes(state?.phase) && !state.replay) return 'normal';
 return actor?.pending || ['awaiting_model','awaiting_acceptance','paused'].includes(phase) ? 'waiting' : 'normal';
}
function deviceTelemetry(id) {
 const physical=state?.frame?.agents?.[id];
 const battery=physical?.battery_percent;
 const last=physical?.updated_at;
 const age=Number.isFinite(last)&&Number.isFinite(state.frame?.sim_time)&&last<=state.frame.sim_time ? state.frame.sim_time-last : null;
 return {battery:Number.isFinite(battery)&&battery>=0&&battery<=100? Math.round(battery)+'%':'—',
         age:age===null?'—':age.toFixed(1)+' s'};
}
function renderActors(){
 if(!state)return;
 const root=$('robotList'), ids=Object.keys(state.actors),key=ids.join(',');
 if(key!==actorKey){
  actorKey=key;$('selectedRobot').replaceChildren(...ids.map(id=>new Option(id+' · '+actorLabel(id),id)));
  if(!ids.includes(selected))selected=ids[0]||null;
  $('selectedRobot').value=selected||'';
 }
 const filter=$('fleetFilter').value,term=$('fleetSearch').value.trim().toLowerCase();
 const shown=ids.filter(id=>(filter==='all'||(filter==='maintenance'?maintenanceActor(id):id.startsWith(filter)))&&
  (!term||term==='等待模型'&&actorHealth(state.actors[id])==='waiting'||[id,actorStatus(state.actors[id]),roleNames[state.actors[id].cooperation?.role],state.actors[id].cooperation?.search?.goal].some(v=>v?.toLowerCase().includes(term))));
 shown.sort((a,b)=>Number(a.slice(1))-Number(b.slice(1))||a.localeCompare(b));
 const prioritized=$('fleetPriority')?.getAttribute('aria-pressed')==='true';
 const attention=prioritized?shown.filter(id=>actorHealth(state.actors[id])!=='normal'):[];
 const normal=prioritized?shown.filter(id=>actorHealth(state.actors[id])==='normal'):shown;
 const order=JSON.stringify([attention,normal]);
 root.dataset.filter=filter;
 if(root.dataset.order!==order){
  root.dataset.order=order;
  const rows=[];
  for(const [level,label,group] of [['attention','需要关注',attention],['normal',prioritized?'运行正常':'全部设备',normal]]){
   if(!group.length)continue;
   const heading=document.createElement('div');heading.className='fleet-group-label';heading.dataset.level=level;
   heading.textContent=label+' · '+group.length;rows.push(heading);
   for(const id of group){
    const row=document.createElement('button');row.type='button';row.className='robot-card';row.dataset.actor=id;
    const name=document.createElement('span');name.className='robot-id';
    const symbol=document.createElement('span');symbol.className='robot-type';symbol.setAttribute('aria-hidden','true');
    symbol.textContent=id.startsWith('U')?'◆':maintenanceActor(id)?'●':'■';
    name.append(symbol,id);
    const status=document.createElement('span');status.className='robot-status';
    const battery=document.createElement('span'),age=document.createElement('span');
    battery.className='robot-telemetry telemetry-battery';age.className='robot-telemetry telemetry-age';
    row.append(name,status,battery,age);row.onclick=()=>chooseActor(id);rows.push(row);
   }
  }
  root.replaceChildren(...rows);
  if(!shown.length)root.textContent=ids.length?'没有匹配的 Agent':'等待场景加载';
 }
 for(const row of root.querySelectorAll('[data-actor]')){
  const id=row.dataset.actor,actor=state.actors[id],health=actorHealth(actor);
  const goal=actor.cooperation?.search?.goal||actor.task?.task_id||'—';
  row.dataset.health=health;row.setAttribute('aria-pressed',String(id===selected));
  row.querySelector('.robot-status').textContent=(health==='fault'?'✕ ':health==='waiting'?'▲ ':'')+
    (actor.error?'模型响应失败':actorStatus(actor))+(health==='normal'&&goal!=='—'?' '+goal:'');
  const telemetry=deviceTelemetry(id);
  row.querySelector('.telemetry-battery').textContent=telemetry.battery;
  row.querySelector('.telemetry-age').textContent=telemetry.age;
  row.title=[id,actorStatus(actor),goal].join(' · ');
 }
 $('fleetCount').textContent=ids.length?ids.length+' 台在场':'—';window.atlasFleetUpdated?.(ids,filter);
}
function showActor(){const s=state?.actors[selected]||{},task=s.task,p=state?.patrol?.actors?.[selected],team=!state?.scene?.cooperation&&state?.scene?.teams?.find(t=>selected===t.ground||selected===t.aerial);$('selectedTitle').textContent=selected?selected+' · '+actorLabel(selected)+(s.cooperation?' · '+(roleNames[s.cooperation.role]||'搜索 / 后备支援'):team?' · '+team.id+'（'+team.ground+'＋'+team.aerial+'）':''):'尚未选择';$('actorStatus').textContent=actorStatus(s);$('taskText').textContent=task?task.mission+'\n'+task.instruction:'等待实际任务传入';$('taskTarget').textContent=s.cooperation?.role?('联合角色 '+roleNames[s.cooperation.role]):s.cooperation?.response_candidate&&s.cooperation.response_committed?'前往报告位置复核 · 连续实际观测后才能报价跟踪':s.cooperation?.search?('搜索区 '+(s.cooperation.search.goal||'等待选择 / 已转入协作')+' · 实际访问 '+s.cooperation.search.own_visits+' 区'):task?.incident_id?'异常 '+task.incident_id+' · 复核位置 '+position(task.waypoint):p?'巡检点 '+p.visited+'/'+p.total+' · 下一点 '+position(p.next_waypoint):task?'分配点 '+position(task.waypoint):'';$('receivedAt').textContent=s.received?'接收时刻 '+s.received_at.toFixed(1)+' s':'';$('decision').textContent=s.pending?'模型正在依据任务与观测决策…':s.decision?.explanation||'等待模型响应';$('modelProof').textContent=s.decision?.model_receipt?(s.decision.model_receipt.mode==='live'?'真实模型响应 · ':'预检脚本决策 · ')+s.decision.sim_time.toFixed(1)+' s':'';const a=s.action;$('tool').textContent=a?(names[a.skill]||a.skill)+(a.skill==='navigate'?' '+position(a.args?.target):' '+(a.args?.object_id||'')):'尚未发出动作';$('feedback').textContent=a?(statuses[a.status]||a.status)+(a.reason?' · '+a.reason:''):'';draw()}
function renderMessages(){let list=state?.communications||[];if($('messageFilter').value==='contracts')list=list.filter(m=>m.id?.startsWith('maintenance:')||/^(PROPOSE|ACK|COMMIT|COMMIT_ACK|ABORT|SEARCH_CLAIM|SEARCH_REPORT|LANE_EVIDENCE|CFP) ·/.test(m.text));if($('messageFilter').value==='handoff')list=list.filter(m=>m.id?.startsWith('maintenance:')||m.text.startsWith('LANE_EVIDENCE ·'));if($('messageFilter').value==='selected')list=list.filter(m=>m.source===selected||m.destination.split('、').includes(selected));const key=JSON.stringify(list);if(key===lastMessages)return;lastMessages=key;const root=$('messageList'),atBottom=root.scrollHeight-root.scrollTop-root.clientHeight<40,scroll=root.scrollTop;root.replaceChildren();for(const m of list){const row=document.createElement('article');row.className='message';row.dataset.kind=m.id?.startsWith('maintenance:')?'maintenance':'message';row.dataset.source=m.source;row.dataset.destination=m.destination;const heading=document.createElement('div');heading.className='message-top';for(const [i,actor] of [m.source,m.destination].entries()){if(i)heading.append(' → ');const b=document.createElement('button');b.type='button';b.textContent=actor;b.onclick=()=>chooseActor(actor);heading.append(b)}const t=document.createElement('time');t.textContent=Number(m.sim_time).toFixed(1)+' s';heading.append(t);const body=document.createElement('p');body.textContent=m.text;row.append(heading,body);root.append(row)}if(!list.length){const p=document.createElement('p');p.className='muted';p.textContent=state?.replay?'此回放时刻尚无通信消息':'尚无实际邻域消息';root.append(p)}$('messageCount').textContent='最近 '+list.length+' 条';root.scrollTop=atBottom?root.scrollHeight:scroll}
function drawLidar(){if(!sensorData)return;const data=sensorData.lidar,canvas=$('lidarCanvas');const width=canvas.clientWidth||320,height=canvas.clientHeight||180;const c=canvasContext(canvas,width,height);c.fillStyle='#07131d';c.fillRect(0,0,width,height);const valid=data.ranges_m.filter(v=>v!==null).sort((a,b)=>a-b),range=Math.min(data.range_max_m,Math.max(5,(valid[Math.floor(valid.length*.9)]||20)*1.12)),r=Math.min(width,height)*.43,cx=width/2,cy=height/2;c.strokeStyle='#254153';c.lineWidth=1;c.font='10px sans-serif';for(let i=1;i<=3;i++){c.beginPath();c.arc(cx,cy,r*i/3,0,Math.PI*2);c.stroke()}c.beginPath();c.moveTo(cx-r,cy);c.lineTo(cx+r,cy);c.moveTo(cx,cy-r);c.lineTo(cx,cy+r);c.stroke();for(let i=0;i<data.ranges_m.length;i++){const distance=data.ranges_m[i];if(distance===null)continue;const ring=Math.floor(i/data.beams_per_ring),angle=data.azimuths_rad?.[i]??(data.angle_min_rad+(i%data.beams_per_ring)*data.angle_increment_rad),d=distance*Math.cos(data.elevations_rad?.[i]??((data.elevations_deg[ring]||0)*Math.PI/180));if(d>range)continue;c.fillStyle=['#4cd2cd','#edbd66','#84aaf5'][ring%3];c.fillRect(cx+Math.sin(angle)*d/range*r-1.5,cy-Math.cos(angle)*d/range*r-1.5,3,3)}c.fillStyle='#e4f5ff';c.beginPath();c.moveTo(cx,cy-5);c.lineTo(cx-4,cy+4);c.lineTo(cx+4,cy+4);c.closePath();c.fill();c.fillStyle='#91a8ba';c.fillText('前方 ↑',8,15);c.fillText('半径 '+range.toFixed(1)+' m',8,height-8);c.fillText(data.elevations_deg.length+' 个扫描层',width-80,15)}

function renderLaneEvidence(vision){
 const box=$('laneDetectionBox'), switcher=$('laneEvidenceSwitch'), incident=vision?.incident;
 const latest=state?.images?.lane_evidence, first=state?.images?.lane_incident_evidence;
 switcher.hidden=!first||first===latest||selected!==vision?.scout||sensorKind!=='rgb'||$('cameraMode').value!=='onboard';
 $('laneLive').hidden=!patrolSensorMode;
 $('laneLive').setAttribute('aria-pressed',String(laneEvidenceFrame==='live'));
 if(switcher.hidden)laneEvidenceFrame=patrolSensorMode?'live':'latest';
 if(laneEvidenceFrame==='live'){
  box.hidden=true;
  $('laneBefore').setAttribute('aria-pressed','false');$('laneLatest').setAttribute('aria-pressed','false');
  return false;
 }
 const before=laneEvidenceFrame==='incident'&&incident&&first;
 const last=before?{status:'blocked',bbox:incident.bbox,reason:incident.description,receipt:incident.vision_receipt}:vision?.last;
 const src=before?first:latest;
 box.hidden=true;
 if(!last||!src||selected!==vision.scout||sensorKind!=='rgb'||$('cameraMode').value!=='onboard')return false;
 $('sensorToggle').disabled=true;$('downloadSensor').disabled=true;
 $('sensorImage').hidden=false;$('sensorEmpty').hidden=true;$('lidarCanvas').hidden=true;
 $('sensorSource').hidden=false;$('sensorSource').textContent=last.crop_pixels?'原挡点相机局部 · 送审画面':'送入模型的原始 RGB';
 $('laneBefore').setAttribute('aria-pressed',String(!!before));$('laneLatest').setAttribute('aria-pressed',String(!before));
 setImage('sensorImage',src);
 const states={blocked:'判定占道',clear:'判定畅通',uncertain:'未能确认'};
 $('sensorStamp').textContent=vision.scout+' · '+states[last.status]+' · '+last.receipt.provider;
 $('sensorRange').textContent=last.reason;
 $('sensorPose').textContent=vision.incident?'事件 '+vision.incident.id+' · '+position(vision.incident.position):'';
 if(last.bbox&&!last.crop_pixels&&$('sensorImage').dataset.source===src){
  const viewport=box.parentElement;
  const width=Math.min(viewport.clientWidth,viewport.clientHeight*16/9),height=width*9/16;
  const [x1,y1,x2,y2]=last.bbox;
  box.style.left=((viewport.clientWidth-width)/2+x1/1000*width)+'px';
  box.style.top=((viewport.clientHeight-height)/2+y1/1000*height)+'px';
  box.style.width=((x2-x1)/1000*width)+'px';
  box.style.height=((y2-y1)/1000*height)+'px';
  box.hidden=false;
 }
 return true;
}
function renderSynchronizedEvidence(vision) {
 const handoff=vision?.air_ground,bundle=handoff?.bundle;
 const air=state?.images?.lane_sync_air,ground=state?.images?.lane_sync_ground;
 $('synchronizedEvidence').hidden=!bundle||!air||!ground;
 if(!bundle||!air||!ground)return;
 $('syncTime').textContent='仿真 '+bundle.sim_time.toFixed(2)+' s · '+(bundle.message_id?'空地线索已关联':'同步取样');
 $('syncAirLabel').textContent=bundle.air.observer+' · LiDAR '+bundle.air_lidar.hits+' 个命中';
 $('syncGroundLabel').textContent=bundle.ground.observer+' · LiDAR '+bundle.ground_lidar.hits+' 个命中';
 setImage('syncAir',air);setImage('syncGround',ground);
}
function renderSensor(){
 const available=!!state?.viewer_available&&replayAt===null;
 renderSynchronizedEvidence(state?.frame?.cooperation_mission?.vision);
 $('sensorToggle').disabled=!available;$('sensorToggle').textContent=sensorEnabled?'暂停采集':'启用采集';$('sensorToggle').setAttribute('aria-pressed',String(sensorEnabled));
 $('downloadSensor').disabled=!sensorData||replayAt!==null;
 if(renderLaneEvidence(state?.frame?.cooperation_mission?.vision))return;
 const recorded=!sensorData&&state?.images?.[selected]&&(replayAt!==null||!state?.viewer_available);
 if(recorded&&sensorKind==='rgb'){$('sensorEmpty').hidden=true;$('sensorImage').hidden=false;$('lidarCanvas').hidden=true;$('sensorSource').hidden=false;$('sensorSource').textContent='原生跟踪相机实录 · 未生成修复';setImage('sensorImage',state.images[selected]);$('sensorStamp').textContent='实录 '+state.frame.sim_time.toFixed(2)+' s · '+selected;$('sensorPose').textContent='位置 '+position(state.frame.agents[selected]?.position);$('sensorRange').textContent='相机视锥 + PhysX 视线 + 仿真语义标签，非 VLM';return}
 const active=sensorData&&sensorData.actor===selected&&sensorData.camera.mode===$('cameraMode').value&&replayAt===null;
 $('sensorSource').hidden=!active;$('sensorSource').textContent=sensorKind==='lidar'?'PhysX 碰撞体扫描':($('cameraMode').value==='follow'?'外部观察视角':'原始仿真 RGB')+' · 生成修复未启用';
 $('sensorEmpty').hidden=!!active;$('sensorEmpty').textContent=replayAt!==null?'回放保留原始录像；实时传感器采集已暂停':!available?'当前时刻没有所选机器人的记录':maintenanceActor(selected)?'在主画面和任务回执中查看增援的动作与复核结果':sensorEnabled?'传感器采样中…':'选择机器人后启用采集';
 $('sensorImage').hidden=!active||sensorKind!=='rgb';$('lidarCanvas').hidden=!active||sensorKind!=='lidar';
 if(!active){$('sensorPose').textContent='';$('sensorRange').textContent='';$('sensorStamp').textContent=replayAt!==null?'此回放时刻未记录所选传感器':'按需采集，切换视角不推进物理';return}
 if(sensorKind==='rgb')setImage('sensorImage',sensorData.camera.image);else drawLidar();
 $('sensorStamp').textContent=(sensorEnabled?'':'已暂停 · ')+sensorData.actor+' · 仿真 '+sensorData.sim_time.toFixed(2)+' s · '+(sensorKind==='rgb'?'960×540':sensorData.lidar.valid_hits+' 个回波 / '+sensorData.lidar.ranges_m.length+' 束');
 $('sensorPose').textContent='位置 '+position(sensorData.state.position)+' m · 速度 '+Math.hypot(...sensorData.state.velocity).toFixed(2)+' m/s';
 const ranges=sensorData.lidar.ranges_m.filter(r=>r!==null);$('sensorRange').textContent='LiDAR '+sensorData.lidar.valid_hits+' / '+sensorData.lidar.ranges_m.length+' 束命中'+(ranges.length?' · 最近 '+Math.min(...ranges).toFixed(2)+' m':'');
}
function drawMap(canvas){
 if(!visibleCanvas(canvas))return;const w=canvas.clientWidth||180,h=canvas.clientHeight||160,c=canvasContext(canvas,w,h);c.fillStyle='#122432';c.fillRect(0,0,w,h);if(!state?.frame||!state.scene?.bounds)return;
 const arena=state.scene.cooperation?.arena,center=arena?.center;const [x0,x1,y0,y1]=state.scene.cooperation?.exploration?.mission_bounds||(center?[center[0]-7,center[0]+7,center[1]-7,center[1]+7]:state.scene.bounds),pad=18,scale=Math.min((w-2*pad)/(x1-x0),(h-2*pad)/(y1-y0)),ox=(w-(x1-x0)*scale)/2,oy=(h-(y1-y0)*scale)/2;
 const project=p=>[ox+(p[0]-x0)*scale,h-oy-(p[1]-y0)*scale];c.strokeStyle='#c7d8cf';c.strokeRect(ox,oy,(x1-x0)*scale,(y1-y0)*scale);c.lineWidth=.5;
 if(window.atlasLayerEnabled?.('gridLayer'))for(let i=1;i<4;i++){c.beginPath();c.moveTo(ox+(x1-x0)*scale*i/4,oy);c.lineTo(ox+(x1-x0)*scale*i/4,h-oy);c.moveTo(ox,oy+(y1-y0)*scale*i/4);c.lineTo(w-ox,oy+(y1-y0)*scale*i/4);c.stroke()}
 for(const [actor,route] of Object.entries(state.scene.patrol_routes||{})){const visited=state.patrol?.actors?.[actor]?.visited||0;for(const [i,point] of route.entries()){const p=project(point);c.fillStyle=i<visited?(actor.startsWith('G')?'#007b68':'#354fa2'):(actor.startsWith('G')?'#a6cabc':'#b9c3e4');c.beginPath();c.arc(p[0],p[1],actor===selected?2:1.2,0,Math.PI*2);c.fill()}}
 const core=state.scene.cooperation?.exploration?.clear_core;if(core){for(const tile of core.tiles){const b=tile.bounds,a=project([b[0],b[2]]),z=project([b[1],b[3]]);c.fillStyle='#172f3b';c.strokeStyle='#2c4b5a';c.lineWidth=.6;c.fillRect(a[0],z[1],z[0]-a[0],a[1]-z[1]);c.strokeRect(a[0],z[1],z[0]-a[0],a[1]-z[1])}if(core.ground_bounds&&!state.scene.cooperation.exploration.factory_ground){const b=core.ground_bounds,a=project(b[0]),z=project(b[1]);c.strokeStyle='#008477';c.lineWidth=1.5;c.strokeRect(a[0],z[1],z[0]-a[0],a[1]-z[1])}}
 for(const road of state.scene.display_road_corridors||[]){c.strokeStyle='#365866';c.lineWidth=Math.max(1,road.width*scale);c.lineJoin='round';c.lineCap='round';c.beginPath();road.points.map(project).forEach((p,i)=>i?c.lineTo(...p):c.moveTo(...p));c.stroke()}c.lineCap='butt';
 const search=state.frame.search_mission||(state.scene.cooperation?.exploration?{sectors:state.scene.cooperation.exploration.sectors,visited:{},trails:{}}:null);if(search){
  window.atlasDrawMapCoverage?.(c,project,search);
  if(window.atlasLayerEnabled?.('trailsLayer'))for(const [a,trail] of Object.entries(search.trails||{})){if(trail.length<2)continue;c.strokeStyle=a.startsWith('G')?'#00847780':'#405ac080';c.lineWidth=a===selected?2:1;c.beginPath();trail.map(project).forEach((p,i)=>i?c.lineTo(...p):c.moveTo(...p));c.stroke()}
  if(window.atlasLayerEnabled?.('coverageLayer'))for(const sector of search.sectors||[]){const p=project(sector.position),visited=!!search.visited?.[sector.id];c.fillStyle=visited?'#b5dcca':sector.kind==='ground'?'#ffffff':'#e7eafa';c.strokeStyle=visited?'#008477':'#8ca4c4';c.lineWidth=1;if(sector.kind==='ground'){c.fillRect(p[0]-3,p[1]-3,6,6);c.strokeRect(p[0]-3,p[1]-3,6,6)}else{c.beginPath();c.arc(...p,2,0,Math.PI*2);c.fill();c.stroke()}}
  const target=state.frame.cooperation_mission?.target;if(target){const p=project(target.position);c.fillStyle='#b64132';c.beginPath();c.arc(...p,5,0,Math.PI*2);c.fill();c.font='11px sans-serif';c.fillText(target.id||'T1',p[0]+7,p[1]-4)}
 }
 const anomaly=state.frame.incident_mission?.incident;if(anomaly?.position){const p=project(anomaly.position);c.fillStyle=anomaly.status==='contained'?'#a96814':'#c44236';c.beginPath();c.arc(p[0],p[1],6,0,Math.PI*2);c.fill();c.font='10px sans-serif';c.fillText('A1'+(anomaly.status==='contained'?' 已隔离':''),p[0]+8,p[1]-5)}
 if(window.atlasSectorFocus){
  const focus=project(window.atlasSectorFocus);
  c.strokeStyle='#f0f4f7';c.lineWidth=2;c.beginPath();c.arc(...focus,9,0,Math.PI*2);c.stroke();
 }
 const robots=[],occupied=[];for(const [actor,s] of Object.entries(state.frame.agents)){
  const p=project(s.position),team=state.scene.teams?.find(t=>actor===t.ground||actor===t.aerial),peer=team&&state.frame.agents[actor===team.ground?team.aerial:team.ground];
  const pairedLabel=w<400&&peer&&Math.hypot(...project(peer.position).map((n,i)=>n-p[i]))<8;
  let y=p[1]+(actor.startsWith('G')?-6:12);if(!pairedLabel)for(let i=0;i<5&&occupied.some(q=>Math.abs(q[0]-p[0])<22&&Math.abs(q[1]-y)<11);i++)y+=actor.startsWith('G')?-12:12;
  occupied.push([p[0],y]);robots.push({actor,x:p[0],y});c.fillStyle=actor.startsWith('G')?'#007b68':'#354fa2';c.beginPath();c.arc(...p,actor===selected?5:3,0,Math.PI*2);c.fill();c.font=(w>400?'12':'9')+'px sans-serif';
  if(!pairedLabel||actor.startsWith('G'))c.fillText(pairedLabel?team.id:actor,Math.min(p[0]+5,w-20),Math.max(12,Math.min(y,h-14)));
  if(actor===selected){c.strokeStyle='#163b33';c.beginPath();c.arc(...p,8,0,Math.PI*2);c.stroke()}
 }
 c.fillStyle='#516c62';c.font='9px sans-serif';c.fillText('场景 XY · 实际位置',6,h-5);canvas._robots=robots;
}
$('mapView').onclick=()=>{mapView=!mapView;if(mapView)cancelInspection();$('mapView').setAttribute('aria-pressed',String(mapView));$('worldMap').hidden=!mapView;$('viewMode').textContent=mapView?'全场定位 · 实际位置':'实际仿真相机';$('overview').hidden=mapView||!state?.images?.overview;$('overlay').hidden=mapView;draw()};
for(const id of ['miniMap','worldMap','missionMiniMap'])$(id).onclick=e=>{const rect=e.currentTarget.getBoundingClientRect(),x=e.clientX-rect.left,y=e.clientY-rect.top;const nearest=(e.currentTarget._robots||[]).map(p=>({...p,d:Math.hypot(p.x-x,p.y-y)})).sort((a,b)=>a.d-b.d)[0];if(nearest&&nearest.d<20){chooseActor(nearest.actor);if(state?.viewer_available&&replayAt===null)camera({actor:nearest.actor})}};

async function requestSensor(){if(laneEvidenceFrame!=='live'&&state?.images?.lane_evidence&&state?.frame?.cooperation_mission?.vision?.scout===selected&&sensorKind==='rgb'&&$('cameraMode').value==='onboard')return;if(!sensorEnabled||sensorBusy||!state?.viewer_available||!selected||maintenanceActor(selected)||replayAt!==null)return;sensorBusy=true;const actor=selected,mode=$('cameraMode').value,token=sensorToken;try{const result=await renderRequest('/api/sensor',{actor,camera_mode:mode});if(token===sensorToken&&actor===selected&&mode===$('cameraMode').value){sensorData=result;renderSensor()}}catch(e){if(token===sensorToken)$('sensorEmpty').textContent=e.message}finally{sensorBusy=false;lastSensorAt=performance.now();if(token!==sensorToken&&sensorEnabled)setTimeout(requestSensor,0)}}
function missionFailure() {
 return state?.phase==='incomplete' && !state.replay ? state.summary : null;
}
function renderCooperation(){
 const mission=state?.frame?.cooperation_mission,enabled=!!state?.scene?.cooperation;document.body.classList.toggle('has-cooperation',enabled);$('cooperationMission').hidden=!enabled;renderMaintenance(mission?.maintenance);if(!enabled)return;const visual=!!state.scene.vision_maintenance; $('cooperationMissionCode').textContent=visual?'通道巡检 C1 · 视觉取证与同物体处置':'联合目标 C1 · 仿真移动载荷 T1'; $('cooperationHold').closest('.joint-metrics').hidden=visual; const search=state?.frame?.search_mission,tracker=mission?.roles?.tracker,preferred=mission?.vision?.scout||tracker||search?.lock?.observer||search?.discovery?.observer||(state?.scene?.cooperation?.exploration?Object.keys(state.actors).find(a=>state.frame?.agents?.[a]?.kind==='aerial'):null);if(preferred&&!manualActor&&selected!==preferred)chooseActor(preferred,false);
 const phase=mission?.phase||(state.phase==='ready'?'waiting':'searching'),labels={waiting:'场景已预热 · 等待启动真实 Agent',searching:'空地分区搜索 · 目标位置未知',locking:'已发现目标 · 空中确认锁定',bidding:'目标已锁定 · 邻域报价',forming:'独立接单 · 长程集合',holding:'空地联合动态围控',paused:'数据过期 · 联合暂停',reforming:'断链恢复 · 换机重新组队',completed:'联合任务完成 · 接管已验证'};
 $('cooperationMission').dataset.phase=phase;$('cooperationPhase').textContent=labels[phase]||phase;
 $('cooperationDescription').textContent=mission?.proposal?'合同 '+mission.proposal.id+' · 临时协调 '+mission.proposal.leader+' · 成员分别接受、到位并确认':'由发现目标的机器人发起协商，每台机器人由独立 Agent 决策。';
 const root=$('cooperationRoles'),members=mission?.roles||{},searching=!!state.scene.cooperation.exploration&&!mission?.proposal;
 const ids=Object.entries(roleNames),fleet=Object.entries(state.frame?.agents||{}),moving=state.phase==='ready'?[]:fleet.filter(([a,s])=>Math.hypot(...(s.velocity||[0,0,0]))>.05),searchCards=[['空中搜索',moving.filter(([a,s])=>s.kind==='aerial').length+' / '+fleet.filter(([a,s])=>s.kind==='aerial').length,'正在移动的无人机'],['地面搜索',moving.filter(([a,s])=>s.kind==='ground').length+' / '+fleet.filter(([a,s])=>s.kind==='ground').length,'正在移动的小车'],['首次发现',search?.discovery?.observer||'未知',search?.discovery?search.discovery.sim_time.toFixed(1)+' s':'目标尚未进入已知状态'],['连续锁定',search?.lock?.observer||'等待',search?.lock?'原生观测已确认':'等待无人机确认']];
 const configuredPairs=state.scene.cooperation.exploration?.patrol_pairs;
 const patrol=mission?.paired_patrol??(visual&&configuredPairs?.length
  ? {pairs:configuredPairs,confirmed:0,total:configuredPairs.length}
  : null);
 root.classList.toggle('paired-patrol',!!patrol);
 if(patrol) searchCards.splice(0,searchCards.length,...patrol.pairs.map(pair=>[
  pair.id+' · '+pair.air+' 与 '+pair.ground,
  pair.ground_report?'空地已确认':pair.ground_arrival?'地面已到点':pair.air_report?'地面车赴点':state.phase==='ready'?'待出发':'无人机巡检',
  pair.ground_report?pair.ground+' → '+pair.air+' · 到点回执':pair.air_report?pair.air+' → '+pair.ground+' · 空中回报':'等待空中回报',
  pair.ground_report?'done':pair.air_report?'active':'waiting',
 ]));
 const key=JSON.stringify(searching?searchCards:ids.map(([r])=>[r,members[r],jointRoleDetail(members[r],r)]));
 if(root.dataset.key!==key){root.dataset.key=key;root.replaceChildren(...(searching?searchCards.map(([label,value,detail,tone])=>{const e=document.createElement('div');e.className='joint-role';if(tone)e.dataset.state=tone;for(const [tag,text] of [['strong',value],['span',label],['small',detail]]){const t=document.createElement(tag);t.textContent=text;e.append(t)}return e}):ids.map(([r,label])=>{const e=document.createElement('div');e.className='joint-role'+(r==='tracker'?' air':'');const actor=members[r],v=state.actors[actor]?.cooperation;e.dataset.ready=String(!!v?.ready);for(const [tag,text] of [['strong',actor||'—'],['span',label],['small',jointRoleDetail(actor,r)]]){const t=document.createElement(tag);t.textContent=text;e.append(t)}return e})))}
 const m=mission?.metrics||{},limit=state.scene.cooperation.hold_seconds||10,hold=m.hold_seconds||0;$('cooperationHold').textContent=hold.toFixed(1)+' / '+limit+' s';$('cooperationProgress').max=limit;$('cooperationProgress').value=hold;
 const ages=Object.values(members).map(a=>state.actors[a]?.cooperation?.tracker_age).filter(v=>v!==null&&v!==undefined),age=ages.length?Math.max(...ages):null;
 $('cooperationHealth').textContent=(age===null?'无有效跟踪数据':'观测年龄 '+age.toFixed(2)+' s')+' · '+(m.formation_error_max===null||m.formation_error_max===undefined?'等待队形':'队形误差 '+m.formation_error_max.toFixed(2)+' m')+' · 载荷位移 '+(m.hold_displacement||0).toFixed(2)+' m';
 $('communicationChannel').textContent='仿真限邻域投递 · 最大扇出 4';$('patrolScope').textContent='重点联合任务：实时跟踪 → 三机器人闭合队形 → 断链暂停 → 换机接管。';$('planText').textContent='保留 scene_002 原有场景与实体比例。联合实验区域由可靠支持面自动选择；当前演示聚焦协同任务，不代表全场覆盖。';$('patrolCount').textContent=hold.toFixed(1)+' / '+limit+' s 联合保持';$('patrolProgress').max=limit;$('patrolProgress').value=hold;
 if(state.scene.cooperation.exploration){
  const spec=state.scene.cooperation.exploration,total=search?.total||spec.sectors.length,visited=search?.visited_count||0;
  const patrolOnly=state.scene.cooperation.patrol_only;
  $('cooperationDescription').textContent=patrolOnly?'空中回报 → 地面复核 → 自主认领分区 → 循环巡检':mission?.proposal?'合同 '+mission.proposal.id+' · 临时协调 '+mission.proposal.leader+' · 独立接单与联合确认':search?.discovery?'首次发现 '+search.discovery.observer+' @ '+search.discovery.sim_time.toFixed(1)+' s · '+(search.lock?'空中锁定 '+search.lock.observer:'等待无人机持续确认'):state.scene.long_road_navigation?'分区巡检 → 异常发现 → H1 / Franka 到场 → 复核放行 → 联合围控':'01 分区搜索 → 02 空中锁定 → 03 长程集合 → 04 联合围控';
  if(!mission?.proposal){$('cooperationHold').textContent=visited+' / '+total+' 区已访问';$('cooperationProgress').max=total;$('cooperationProgress').value=visited;$('cooperationHealth').textContent=patrolOnly?'Agent 自主认领可达分区，实际到点后回报':search?.discovery?'发现报告已进入邻域协商':'目标尚未被原生传感器发现；每个 Agent 自主选择搜索区'}
  $('patrolCount').textContent=visited+' / '+total+' 区已访问';$('patrolProgress').max=total;$('patrolProgress').value=visited;$('patrolScope').textContent='实际到达模型选择的搜索区，不代表逐像素覆盖。';
  const gb=spec.ground_bounds,mb=spec.mission_bounds;
  const air=mb?'搜索空域 '+(mb[1]-mb[0]).toFixed(1)+'×'+(mb[3]-mb[2]).toFixed(1)+' 世界单位\n':'';
  const ground=gb?(spec.factory_ground?'仿真道路分布范围 ':'可靠地面包络 ')+(gb[1][0]-gb[0][0]).toFixed(1)+'×'+(gb[1][1]-gb[0][1]).toFixed(1)+'\n':'';
  const area=Number.isFinite(spec.supported_ground_area)?'连通地面支持 '+spec.supported_ground_area.toFixed(1)+' 平方单位\n':'';
  $('planText').textContent=air+ground+area+(patrolOnly?'空域覆盖清晰核心区；地面沿可辨道路的仿真网格巡检。\n':(spec.factory_ground?'道路为源图推断的仿真代理，非实测重建。\n':'')+'目标与搜索状态未知；几何地图预加载。\n')+'场景与机器人原尺度保持，绝对米制未实测。';
 }
 if(visual){
  const failure=missionFailure();
  const inspection=failure?.vision??mission?.vision;
  const labels={patrolling:'空地联合巡检',approaching:'巡检车前往观察位',inspecting:'视觉判定 · 通道是否占道',responding:'同物体处置',
                verifying:'复拍验收',verified:'异常已处置 · 放行',clear_lane:'通道畅通',failed:'视觉判定未完成'};
  $('cooperationPhase').textContent=failure?.maintenance?.error?'增援处置中断'
   : labels[inspection?.phase]||(state.phase==='ready'?'场景已就绪 · 等待启动':'等待启动视觉巡检');
  $('cooperationDescription').textContent=inspection?.incident
   ? [inspection.incident.id,state.scene.vision_maintenance?.interaction_asset?.label,
      inspection.incident.observer+' 视觉识别',inspection.incident.range_hits+' 条测距命中同一物体'].filter(Boolean).join(' · ')
   : inspection?.phase==='patrolling'&&patrol
     ? '无人机回报 → 地面到点 → 回传确认 · '+patrol.confirmed+' / '+patrol.total+' 组完成'
     : '原生相机识别占道，测距绑定实物后再请求增援。';
 }
}
function renderMaintenance(currentMaintenance) {
 const available = state?.scene?.scene_id==='scene_002' && state.scene.long_road_navigation;
 const failure=missionFailure();
 const maintenance=failure?.maintenance??currentMaintenance;
 const vision=failure?.vision??state?.frame?.cooperation_mission?.vision;
 const status=$('maintenanceStatus');
 status.hidden = !available || (!maintenance && !vision);
 if (!available) return;
 status.dataset.tone=maintenance?.error||vision?.error?'error':['verified','clear_lane'].includes(vision?.phase)?'resolved':'active';
 const phases = {standby:'H1 / Franka 待调度',dispatching:'已发增援请求 · 已核定 H1 入口和 Franka 工位',deploying:'H1 在入口部署 · Franka 抓取工位就绪',
  starting:'增援已加入当前场景',approach:'H1 正在到场复检 · Franka 待命',pick_pending:'H1 已复检确认异常 · 等待 Franka 抓取',
  relocating:'Franka 正在夹取并移出障碍',verify:'H1 复扫通道',traversing:'H1 步行验收通道',
  released:vision?'H1 已完成通行 · 等待地面车复拍':'H1 已放行 · 地面车继续围控',failed:'增援处置未完成'};
 const visualPhases={patrolling:'空地巡检进行中 · H1 与 Franka 待命',approaching:'巡检车前往通道观察位',inspecting:'DeepSeek 正在判定通道是否占道',
  verifying:'H1 已确认通行 · G4 正在复拍',verified:'异常已解除 · 地面车恢复通行',
  clear_lane:'两帧确认通道畅通',failed:'视觉判定未通过'};
 $('maintenancePhase').textContent = vision&&vision.phase!=='responding'
  ? visualPhases[vision.phase] : phases[maintenance?.phase || 'standby'];
 const observer = maintenance?.report?.observer;
 const anchors = maintenance?.deployment_anchors;
 const coordinates = maintenance?.dynamic_site && anchors?.H1 && anchors?.M1
   ? ' · H1 入口 '+position(anchors.H1)+' · Franka 工位 '+position(anchors.M1) : '';
 $('maintenanceEvidence').textContent = maintenance?.error || vision?.error || (observer
  ? observer+' 发现 '+maintenance.report.id+' · '+(maintenance.active_actors.length ? '12 台在线' : '正在增援')+
    (maintenance.grasp_verified ? ' · 抓取已验证' : '')+
    (maintenance.lift_m>.02 ? ' · 障碍抬升 '+maintenance.lift_m.toFixed(2)+' m' : '')+coordinates
  : vision?.phase==='patrolling' ? '本组完成空地交接后开始相机巡检'
    : vision ? vision.scout+' · 原生相机取证 · '+vision.observations+' 帧' : '5 架无人机与 5 台地面车出发，发现异常后增援');
}
function renderIncident(){
 const enabled=!!state?.scene?.incident;document.body.classList.toggle('has-incident-mission',enabled);$('incidentMission').hidden=!enabled;
 $('communicationChannel').textContent=state?.scene?.communication_channel==='mission_bus'?'任务总线实投递':'实际邻域投递';if(!enabled)return;
 const mission=state.frame?.incident_mission,incident=mission?.incident||{},phase=mission?.timeline?.some(e=>e.event==='incident_mission_completed'&&e.phase==='completed')?'completed':mission?.phase;
 const labels={surveying:'全场巡检中',reporting:'异常已发现 · 上报协调',responding:'地面响应中',isolating:'已复核 · 等待隔离标记',resuming:'隔离已标记 · 恢复巡检',completed:'巡检与异常闭环已完成'};
 $('missionPhase').textContent=mission?labels[phase]||phase:'任务待命';
 $('incidentStatus').textContent=incident.status==='contained'?'A1 已隔离，等待人工处理':incident.assigned_actor?'A1 · '+incident.detected_by+'发现 → '+incident.assigned_actor+'响应':incident.detected_by?'A1 · '+incident.detected_by+'发现异常':'异常尚未发现';
 $('incidentMission').title='异常为仿真注入；发现依据相机视锥、PhysX视线与模拟语义标签，非VLM识别。隔离不是修复。';
 const coverage=state.patrol?.coverage;$('missionCoverage').textContent=coverage?'实际姿态名义足迹：地面 '+(coverage.ground.fraction*100).toFixed(1)+'% / 空中 '+(coverage.aerial.fraction*100).toFixed(1)+'%':'';
}
function adoptState(data){
  state=data;
  window.consoleState=data;
  if(!browserSceneActive)return;
  inspection.agents=data.frame?.agents||{};
  browserSceneRuntime.setActors(inspection.agents);
  const follow=inspection.agents[followedActor];
  if(follow)inspection.camera=browserSceneRuntime.update({focus:browserActorFocus(follow)});
}
function renderState(data){const changed=lastRun!==data.run_id;if(changed){nativeViewSelected=false;followedActor=null;window.atlasSectorFocus=null;if(data.scene?.cooperation)$('messageFilter').value=data.scene.cooperation.exploration?.factory_ground?'all':'contracts';manualActor=false;lastRun=data.run_id;if(!browserSceneActive||browserSceneId!==browserSceneKey(data.scene)||data.replay)cancelInspection();sensorData=null;sensorToken++;lastMessages=''}lastPanelRefresh=performance.now();deferredPanels=false;adoptState(data);
 const continued=data.phase==='running'&&!data.replay&&data.frame?.cooperation_mission?.continuous_patrol?.resumed_at!=null;
 if(changed||patrolSensorMode!==continued){patrolSensorMode=continued;laneEvidenceFrame=continued?'live':'latest';}
const scenes=JSON.stringify(data.scenes||[]);if(sceneKey!==scenes){sceneKey=scenes;$('sceneSelect').replaceChildren(...(data.scenes||[]).map(s=>{const o=new Option(s.label+(s.available?'':' · 未准备'),s.id);o.disabled=!s.available;if(s.default)o.selected=true;return o}))}const entry=(data.scenes||[]).find(s=>s.id===$('sceneSelect').value);$('sceneDescription').textContent=entry?.description||'';const active=['starting','running','stopping'].includes(data.phase);document.body.toggleAttribute('data-task-active',active);const startupPreview=data.phase==='starting'&&!data.frame?data.startup_preview:null;$('phase').textContent=data.replay?'实录回放':phases[data.phase]||data.phase;$('clock').textContent=(data.frame?.sim_time||0).toFixed(1)+' s';$('service').textContent=(data.providers||[]).join(' / ')+(data.verified?' · 闭环已验证':'');$('start').disabled=launchPending||active||data.phase==='preparing'||data.replay||archiveView;
 $('start').textContent=launchPending?'正在提交…':data.replay||archiveView?'回放中':data.phase==='preparing'?'场景预热中…':active?phases[data.phase]:'启动真实 Agent';$('stop').disabled=!data.worker_alive||['ready','stopped','stopping'].includes(data.phase)||data.replay;$('mission').disabled=active||data.replay;$('sceneSelect').disabled=active||data.replay;if(!edited&&data.mission)$('mission').value=data.mission;$('sceneTitle').textContent=data.scene?.scene_label||data.scene?.scene_id||'场景待加载';$('scaleNote').textContent=data.scene?.scene_scale_note||'场景尺度尚未实测标定。';$('counts').textContent=Object.values(data.actors).filter(a=>a.received).length+'/'+Object.keys(data.actors).length+' 已接收 · '+(data.decision_count||0)+' 次响应';if(!exploring)setImage('overview',window.atlasSceneBase?.()?.image||data.images?.overview||startupPreview);$('empty').toggleAttribute('data-startup-preview',!!startupPreview);$('empty').hidden=!!data.frame;$('loader').hidden=!['starting','preparing'].includes(data.phase);$('emptyTitle').textContent=['starting','preparing'].includes(data.phase)?'正在准备场景':data.phase==='failed'?'运行尚未完成':'选择场景，下达巡检任务';$('startupText').textContent=startupPreview?'原生场景预览 · 正在初始化本轮任务':data.startup?.phase||'场景与机器人准备好后，任务会传入真实 Agent。';$('startupTime').textContent=data.phase==='starting'?'相机和雷达按需加载，无需等待全部视角':'';const startup=data.startup;$('startupBadge').textContent=startup?.ready_seconds!==undefined?(startup.warm?'复用场景 ':'场景就绪 ')+startup.ready_seconds.toFixed(1)+' s':'';if(exploring&&!browserSceneActive&&!data.viewer_available){exploring=false;inspection=null}$('seek').max=data.duration||1;$('seek').value=data.frame?.sim_time||0;$('seek').disabled=!data.frame||active;$('replay').disabled=!data.frame||active;$('play').hidden=replayAt===null;$('live').hidden=replayAt===null&&!archiveView;$('timeLabel').textContent=replayAt===null?'● 实时':'● 回放';$('explore').disabled=!data.viewer_available||replayAt!==null;for(const id of ['zoomIn','zoomOut','rotateLeft','focusRobot','wholeScene','resetCamera'])$(id).disabled=(!data.viewer_available&&!browserSceneActive)||replayAt!==null;$('explore').setAttribute('aria-pressed',String(exploring));$('viewMode').textContent=mapView?'全场定位 · 实际位置':browserSceneActive?browserViewLabel():exploring?'自由三维视角':data.replay?'实际任务回放':data.frame?.camera?.director_focus==='maintenance'?'工位近景 · Isaac 相机':data.frame?.camera?.director_focus&&data.frame.camera.director_focus!=='joint_team'?'分区搜索 · '+data.frame.camera.director_focus+' 区域':'实际仿真相机';const p=data.patrol||{};$('patrolCount').textContent=(p.visited||0)+' / '+(p.total||0);$('patrolProgress').max=p.total||1;$('patrolProgress').value=p.visited||0;const plan=data.scene?.patrol_plan;$('planText').textContent=plan?'地面支持 '+plan.ground_supported_area_m2.toFixed(0)+' m²\n地面分配 '+plan.ground_assigned_area_m2.toFixed(0)+' m²\n空中规划 '+plan.aerial_cleared_footprint_m2.toFixed(0)+' m²\n'+plan.waypoints+' 个分配巡检点\n'+(plan.quality_anchors?'出生点依据多方向画面评分。\n':'')+'未建模/不连通地面不计作已覆盖。':'当前场景使用既有导航区域。';const footprint=p.coverage;$('patrolScope').textContent=footprint?'实际位置的名义足迹：地面 '+(footprint.ground.fraction*100).toFixed(1)+'% · 空中 '+(footprint.aerial.fraction*100).toFixed(1)+'%（不代表逐像素可见性）':'仅统计实际到达的分配巡检点';renderActors();showActor();renderMessages();renderSensor();renderIncident();renderCooperation();window.atlasRefresh?.()}
function update(data){
  if(browserSettle&&lastRun===data.run_id&&state?.phase===data.phase&&performance.now()-lastPanelRefresh<1200){
    adoptState(data);
    deferredPanels=true;
    draw(false);
    return;
  }
  const payload=JSON.stringify(data);
  if(payload===lastStatePayload&&lastExploring===exploring&&!deferredPanels)return;
  renderState(data);
  lastStatePayload=payload;
  lastExploring=exploring;
}
async function refresh(){if(busy)return;busy=true;try{const query=new URLSearchParams();if(replayAt!==null)query.set('at',replayAt);if(archiveView)query.set('recorded','1');const response=await fetch('/api/state?'+query);if(!response.ok)throw Error('状态读取失败');document.body.removeAttribute('data-disconnected');update(await response.json())}catch(e){
 lastStatePayload=null;$('phase').textContent='连接重试中';
 document.body.setAttribute('data-disconnected','');$('opsTaskPhase').textContent='连接中断 · 显示最后状态';
}finally{busy=false}}
// Isaac serializes sensor and overview rendering; preserve request order without blocking UI input.
function renderRequest(route,body){
 const pending=renderTail.then(async()=>{
  if(route==='/api/view'){
   for(const delay of [160,320]){
    try{return await postView(body)}
    catch(error){
     if(error.message!=='相机正在渲染，请稍候')throw error;
     await new Promise(resolve=>setTimeout(resolve,delay));
    }
   }
  }
  return route==='/api/view'?postView(body):post(route,body);
 });
 renderTail=pending.catch(()=>{});
 return pending;
}
async function post(route,body){const response=await fetch(route,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});const data=await response.json();if(!response.ok)throw Error(data.error||'操作失败');return data}
function decodeViewFrame(encoded,key){
  let codec=viewCodec;
  if(key){
    let sps=-1;
    for(let i=0;i+7<encoded.length;i++){
      if(encoded[i]===0&&encoded[i+1]===0&&encoded[i+2]===0&&encoded[i+3]===1&&(encoded[i+4]&31)===7){sps=i+5;break}
    }
    if(sps<0)throw Error('H.264 参数缺失');
    codec='avc1.'+Array.from(encoded.subarray(sps,sps+3),byte=>byte.toString(16).padStart(2,'0')).join('');
  }
  if(viewDecoder?.state!=='configured'||codec!==viewCodec){
    if(!key)throw Error('等待 H.264 关键帧');
    if(viewDecoder&&viewDecoder.state!=='closed')viewDecoder.close();
    viewDecoder=new VideoDecoder({
      output:frame=>{if(viewOutput)viewOutput.resolve(frame);else frame.close()},
      error:error=>viewOutput?.reject(error)
    });
    viewDecoder.configure({codec,optimizeForLatency:true});
    viewCodec=codec;
  }
  let timeout;
  return new Promise((resolve,reject)=>{
    viewOutput={resolve,reject};
    timeout=setTimeout(()=>reject(Error('H.264 解码超时')),850);
    viewDecoder.decode(new EncodedVideoChunk({type:key?'key':'delta',timestamp:++viewTimestamp,data:encoded}));
  }).finally(()=>{clearTimeout(timeout);viewOutput=null});
}
async function postView(body){
  if(!hardwareView)return post('/api/view',body);
  const response=await fetch('/api/view',{
    method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({...body,transport:'h264',reference:viewReference})
  });
  if(!response.ok||response.headers.get('Content-Type')!=='application/vnd.atlas.view'){
    const data=await response.json();
    if(!response.ok)throw Error(data.error||'操作失败');
    hardwareView=false;
    return data;
  }
  try{
    return await unpackView(await response.arrayBuffer());
  }catch{
    hardwareView=false;
    viewReference=null;
    if(viewDecoder&&viewDecoder.state!=='closed')viewDecoder.close();
    return post('/api/view',{quality:body.quality||'detail'});
  }
}
function unpackView(buffer){
  const decoding=viewDecodeTail.then(async()=>{
    const length=new DataView(buffer).getUint32(0);
    if(length>=buffer.byteLength-4)throw Error('视角帧不完整');
    const info=JSON.parse(new TextDecoder().decode(new Uint8Array(buffer,4,length)));
    const frame=await decodeViewFrame(new Uint8Array(buffer,4+length),info.key_frame);
    viewReference=info.frame_id;
    return {...info,frame};
  });
  viewDecodeTail=decoding.catch(()=>{});
  return decoding;
}
$('taskForm').onsubmit=async event=>{
 event.preventDefault();
 if(replayAt!==null||archiveView||launchPending)return;
 const button=$('start');
 launchPending=true;button.disabled=true;button.textContent='正在提交…';$('error').textContent='';
 try{
  await post('/api/start',{mission:$('mission').value,scene:$('sceneSelect').value});
  replayAt=null;playing=false;button.textContent='等待仿真状态…';
 }catch(error){
  $('error').textContent=error.message;
  button.disabled=false;button.textContent='启动真实 Agent';
 }finally{
  launchPending=false;lastStatePayload=null;refresh();
 }
};
$('mission').oninput=()=>edited=true;$('sceneSelect').onchange=()=>{sceneEdited=true;const entry=state?.scenes.find(s=>s.id===$('sceneSelect').value);$('sceneDescription').textContent=entry?.description||''};$('fleetFilter').onchange=renderActors;$('selectedRobot').onchange=e=>chooseActor(e.target.value);$('messageFilter').onchange=()=>{lastMessages='';renderMessages()};
$('sensorTab').onclick=()=>document.querySelector('.inspector').scrollIntoView({behavior:'smooth',block:'start'});$('taskTab').onclick=()=>$('taskPanel').scrollIntoView({behavior:'smooth',block:'start'});$('sensorToggle').onclick=()=>{sensorEnabled=!sensorEnabled;renderSensor();if(sensorEnabled)requestSensor()};$('cameraMode').onchange=()=>{sensorToken++;sensorData=null;lastSensorAt=0;renderSensor();requestSensor()};for(const kind of ['rgb','lidar'])$(kind+'Mode').onclick=()=>{sensorKind=kind;$('rgbMode').setAttribute('aria-pressed',String(kind==='rgb'));$('lidarMode').setAttribute('aria-pressed',String(kind==='lidar'));renderSensor()};$('downloadSensor').onclick=()=>{if(!sensorData)return;const data=structuredClone(sensorData);const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([JSON.stringify(data,null,2)],{type:'application/json'}));a.download=selected+'_sensors_'+sensorData.sim_time.toFixed(2)+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000)};
$('replay').onclick=()=>{cancelInspection();replayAt=0;playing=true;$('play').textContent='暂停';refresh()};$('play').onclick=()=>{playing=!playing;$('play').textContent=playing?'暂停':'播放'};$('seek').oninput=e=>{cancelInspection();replayAt=Number(e.target.value);playing=false;$('play').textContent='播放';refresh()};$('live').onclick=()=>{archiveView=false;replayAt=null;playing=false;refresh()};
function drawNow(redrawMaps=true){if(redrawMaps){$('missionMiniMap').hidden=!state?.scene?.cooperation?.exploration;if(!$('missionMiniMap').hidden)drawMap($('missionMiniMap'));drawMap($('miniMap'));if(mapView)drawMap($('worldMap'));}const el=$('viewport'),canvas=$('overlay');if(!visibleCanvas(canvas)||!state?.frame)return;const w=el.clientWidth,h=el.clientHeight,c=canvasContext(canvas,w,h),base=window.atlasSceneBase?.(),viewCamera=exploring&&inspection?inspection.camera:base?.camera||state.frame.camera,eye=viewCamera?.eye||state.scene.camera_eye,target=viewCamera?.target||state.scene.camera_target;if(!eye||!target)return;const sub=(a,b)=>a.map((x,i)=>x-b[i]),dot=(a,b)=>a.reduce((n,x,i)=>n+x*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],norm=a=>a.map(x=>x/Math.hypot(...a));const f=norm(sub(target,eye));let up=[0,0,1];if(Math.hypot(...cross(f,up))<1e-6)up=[1,0,0];const right=norm(cross(f,up)),top=cross(right,f),res=viewCamera?.resolution||state.scene.resolution||[1920,1080],fit=(el.dataset.fit==='cover'?Math.max:Math.min)(w/res[0],h/res[1]),vw=res[0]*fit,vh=res[1]*fit,ox=(w-vw)/2,oy=(h-vh)/2;const bounds=[Math.max(0,ox),Math.max(0,oy),Math.min(w,vw),Math.min(h,vh)];function project(p){const v=sub(p,eye),z=dot(v,f),focal=viewCamera?.focal_mm||18;return z>0?[ox+vw/2+dot(v,right)/z*vw*focal/20.955,oy+vh/2-dot(v,top)/z*vw*focal/20.955]:null}window.atlasDrawSceneLayers?.(c,project,bounds,viewCamera);const joint=state.frame.cooperation_mission;if(joint?.target){const q=project(joint.target.position);if(q){const pending=joint.vision?.phase!=='verified'&&joint.phase!=='completed';const label=(joint.target.id||'T1')+(pending?' 待处置':' 已复验');c.strokeStyle=pending?'#E667D6':'#E9EBED';c.lineWidth=2;c.beginPath();c.arc(...q,5,0,Math.PI*2);c.stroke();c.font='12px sans-serif';c.fillStyle='#16191c';c.fillRect(q[0]+8,q[1]-21,c.measureText(label).width+8,16);c.fillStyle=c.strokeStyle;c.fillText(label,q[0]+12,q[1]-9)}const polygon=['blocker_0','blocker_1','blocker_2'].map(r=>state.frame.agents[joint.roles?.[r]]?.position).filter(Boolean).map(project);if(polygon.length===3&&polygon.every(Boolean)){c.strokeStyle=joint.metrics?.enclosed?'#008477':'#c17727';c.fillStyle='rgba(0,132,119,.09)';c.lineWidth=2;c.beginPath();c.moveTo(...polygon[0]);for(const v of polygon.slice(1))c.lineTo(...v);c.closePath();c.fill();c.stroke()}}const anomaly3d=state.frame.incident_mission?.incident;if(anomaly3d?.position){const p=project(anomaly3d.position);if(p){c.fillStyle="#fff6e8";c.fillRect(p[0]+8,p[1]-26,100,22);c.strokeStyle="#bc4b32";c.strokeRect(p[0]-6,p[1]-6,12,12);c.fillStyle="#873723";c.font="11px sans-serif";c.fillText(anomaly3d.status==="contained"?"A1 已标记隔离":"A1 待复核异常",p[0]+12,p[1]-11)}}window.atlasDrawLinks?.(c,project,exploring&&inspection?inspection.agents:state.frame.agents,bounds);window.atlasDrawDeployment?.(c,project,bounds);const occupied=[];canvas._actors=[];for(const [actor,s] of Object.entries(exploring&&inspection?inspection.agents:state.frame.agents)){const pair=!exploring&&state.frame.camera?.director_pair,projected=(base||!!joint&&!joint.vision||pair)&&actor.startsWith('U'),projectionZ=base?target[2]:pair?(state.frame.agents['G'+actor.slice(1)]?.position[2]??target[2]):joint?.target?.position?.[2]||0,displayPosition=projected?[s.position[0],s.position[1],projectionZ]:s.position,p=project(displayPosition);if(projected&&!base&&joint?.target&&actor!==joint.roles?.tracker&&actor!==selected)continue;if(!p||p[0]<bounds[0]||p[0]>bounds[0]+bounds[2]||p[1]<bounds[1]||p[1]>bounds[1]+bounds[3])continue;const health=actorHealth(state.actors[actor]);const color=health==='fault'?'#F05D53':health==='waiting'?'#E9A53A':'#E9EBED';const lift=browserSceneActive?({ground:.48,aerial:.03,humanoid:.87,manipulator:.84}[s.kind]||0):0,labelPoint=lift?project([s.position[0],s.position[1],s.position[2]+lift])||p:p;let x=labelPoint[0]+(projected?25:-15),y=labelPoint[1]+(projected?30:-27);if(y<bounds[1]+4)y=p[1]+12;const labelY=y;for(let i=0;i<12;i++){if(!occupied.some(b=>Math.abs(x-b[0])<35&&Math.abs(y-b[1])<23))break;x=labelPoint[0]-15+(i%3-1)*38;y=labelY-Math.floor(i/3)*23}occupied.push([x,y]);const intent=actor===selected?actorStatus(state.actors[actor]):'';const label=actor+(intent?' · '+intent:'');c.font='12px sans-serif';const labelWidth=c.measureText(label).width+13;
 x=Math.max(bounds[0]+2,Math.min(x,bounds[0]+bounds[2]-labelWidth-2));
 y=Math.max(bounds[1]+2,Math.min(y,bounds[1]+bounds[3]-21));
 c.lineWidth=1;c.strokeStyle='rgba(230,237,242,.58)';
 c.beginPath();c.moveTo(...p);c.lineTo(x+9,y+19);c.stroke();
 c.fillStyle=color;c.strokeStyle='#171d22';c.lineWidth=1.5;c.beginPath();
 if(actor.startsWith('U')){c.moveTo(p[0],p[1]-5);c.lineTo(p[0]+5,p[1]);c.lineTo(p[0],p[1]+5);c.lineTo(p[0]-5,p[1]);c.closePath();}
 else c.rect(p[0]-4,p[1]-4,8,8);
 c.fill();c.stroke();
 canvas._actors.push({actor,x,y,width:labelWidth,point:p});
 c.fillStyle=actor===selected?'#e9ebed':'rgba(15,20,24,.91)';c.beginPath();c.roundRect(x,y,labelWidth,19,2);c.fill();c.fillStyle=actor===selected?'#0f1113':color;c.fillText(label,x+6,y+13);if(actor===selected){c.strokeStyle='#fff';c.beginPath();c.arc(...p,8,0,Math.PI*2);c.stroke();const a=state.actors[actor]?.action;if(['navigate','search','joint_control','track_target'].includes(a?.skill)&&a.status==='running'&&a.args?.target){const goal=a.args.target,q=project(goal.length===2?[...goal,s.position[2]]:goal);if(q){c.setLineDash([4,5]);c.beginPath();c.moveTo(...p);c.lineTo(...q);c.stroke();c.setLineDash([])}}}}}
function browserActorFocus(actor){
  const center=actor.position.slice();
  center[2]+={ground:.12,manipulator:.30}[actor.kind]||0;
  return center;
}
function moveBrowserScene(command){
  const agents=state?.frame?.agents||{},actor=agents[command.actor];
  if(actor){
    const distance={ground:3,aerial:.75,humanoid:4.5,manipulator:2.6}[actor.kind]||4;
    command={...command,focus:browserActorFocus(actor),distance,heading:(actor.yaw||0)+.65,pitch:actor.kind==='aerial'?.72:.28};
  }
  if(command.preset==='scene')command={reset:true};
  const interactive=Boolean(command.zoom||command.orbit||command.pan);
  inspection={camera:browserSceneRuntime.update(command,interactive),agents};
  $('cameraDistance').textContent=Math.hypot(...inspection.camera.eye.map((v,i)=>v-inspection.camera.target[i])).toFixed(1)+' m';
  draw(false);
}
function settleBrowserMotion(){
  browserSettle=0;
  if(deferredPanels&&state){renderState(state);lastStatePayload=null;}
  draw(false);
}
function deactivateBrowserScene(){
  browserActivation=null;
  cancelAnimationFrame(browserMotionFrame);
  browserMotionFrame=0;
  browserMotionPending={};
  clearTimeout(browserSettle);
  browserSettle=0;
  browserSceneActive=false;
  browserSceneRuntime?.setActive(false);
  $('browserSceneFrame').hidden=true;
  const button=$('browserSceneToggle');
  button.textContent='快速漫游';
  button.setAttribute('aria-pressed','false');
  button.disabled=false;
}
function browserSceneKey(scene){
  return JSON.stringify([scene?.scene_id,scene?.scene_usd,scene?.scene_scale,scene?.scene_translation,scene?.scene_orientation]);
}
function browserSceneMatches(manifest,scene){
  return manifest.scene===scene?.scene_id&&manifest.scale===scene.scene_scale&&
    JSON.stringify(manifest.translation)===JSON.stringify(scene.scene_translation)&&
    JSON.stringify(manifest.orientation)===JSON.stringify(scene.scene_orientation);
}
function visibleScenePose(){
  return inspection?.camera||window.atlasSceneBase?.()?.camera||state?.frame?.camera;
}
function overviewScenePose(configuration){
  const director=configuration?.cooperation?.director;
  if(director?.search_eye&&director.search_target)return {eye:director.search_eye,target:director.search_target};
  if(configuration?.camera_eye&&configuration.camera_target)return {eye:configuration.camera_eye,target:configuration.camera_target};
  return visibleScenePose();
}
function canBrowseScene(){
  return Boolean(state?.viewer_available||state?.frame?.camera)&&!archiveView&&replayAt===null;
}
function browserViewLabel(){
  return (state.viewer_available?'浏览器三维 · ':'末帧三维预览 · ')+browserSceneRuntime.device;
}
function prepareBrowserScene(configuration,pose){
  const key=browserSceneKey(configuration);
  if(browserSceneLoad?.key===key)return browserSceneLoad;
  const loading={key,error:null};
  browserSceneLoad=loading;
  browserSceneRuntime?.close();
  browserSceneRuntime=null;
  browserSceneId=null;
  const old=$('browserSceneFrame'),canvas=old.cloneNode(false);
  old.replaceWith(canvas);
  loading.result=(async()=>{
    const base='/browser-scene/'+encodeURIComponent(configuration.scene_id)+'/';
    const response=await fetch(base+'manifest.json');
    if(!response.ok)throw Error('此场景的快速漫游资产尚未准备');
    const manifest=await response.json();
    if(!browserSceneMatches(manifest,configuration))throw Error('当前场景配置与快速漫游资产不匹配');
    const {loadBrowserScene}=await import('/browser_scene.js?v=5');
    const runtime=await loadBrowserScene(canvas,manifest,base,overviewScenePose(configuration)||pose);
    if(browserSceneLoad!==loading){runtime.close();return null}
    runtime.setActive(false);
    browserSceneRuntime=runtime;
    browserSceneId=key;
    return runtime;
  })().catch(error=>{loading.error=error;return null});
  return loading;
}
function warmBrowserScene(){
  const configuration=state?.scene,pose=visibleScenePose();
  if(!canBrowseScene()||!configuration?.scene_id||!pose?.eye||!pose?.target||browserSceneActive||
     document.hidden||navigator.connection?.saveData)return;
  prepareBrowserScene(configuration,pose);
  if(state.phase==='running'&&state.frame&&!nativeViewSelected&&!exploring&&!mapView&&
     !browserActivation&&window.atlasWantsLiveScene?.()&&browserSceneRuntime&&browserSceneId===browserSceneKey(configuration)){
    activateBrowserView(overviewScenePose(configuration),{});
  }
}
function activateBrowserView(pose,command){
  discardNativeView();
  browserSceneRuntime.align(pose);
  browserSceneRuntime.setActors(state?.frame?.agents||{});
  browserSceneRuntime.setActive(true);
  browserSceneActive=true;
  exploring=true;
  mapView=false;
  $('overview')._wanted=null;
  $('overview').hidden=true;
  $('viewFrame').hidden=true;
  $('worldMap').hidden=true;
  $('overlay').hidden=false;
  $('browserSceneFrame').hidden=false;
  $('cameraDistance').hidden=false;
  for(const id of ['zoomIn','zoomOut','rotateLeft','focusRobot','wholeScene','resetCamera'])$(id).disabled=false;
  $('viewMode').textContent=browserViewLabel();
  const button=$('browserSceneToggle');
  button.textContent='返回原生';
  button.setAttribute('aria-pressed','true');
  button.disabled=false;
  $('error').textContent='';
  moveBrowserScene(command);
}
function requestBrowserView(command={},explicit=false){
  const configuration=state?.scene,pose=visibleScenePose();
  if(!canBrowseScene()||!configuration?.scene_id||!pose?.eye||!pose?.target)return false;
  if(browserSceneId===browserSceneKey(configuration)){
    activateBrowserView(pose,command);
    return true;
  }
  if(browserActivation){
    mergeCamera(command,browserActivation.motion);
    return true;
  }
  let load=prepareBrowserScene(configuration,pose);
  if(load.error){
    if(!explicit)return false;
    browserSceneLoad=null;
    load=prepareBrowserScene(configuration,pose);
  }
  const activation={motion:{},run:state.run_id};
  mergeCamera(command,activation.motion);
  browserActivation=activation;
  const button=$('browserSceneToggle');
  button.textContent='加载三维场景…';
  button.disabled=true;
  load.result.then(runtime=>{
    if(browserActivation!==activation||state?.run_id!==activation.run)return;
    browserActivation=null;
    button.disabled=false;
    if(runtime&&browserSceneRuntime===runtime){
      activateBrowserView(pose,activation.motion);
    }else{
      button.textContent='快速漫游';
      if(explicit)$('error').textContent=load.error?.message||'快速漫游暂不可用';
      if(Object.keys(activation.motion).length)manipulateNativeView(activation.motion);
    }
  });
  return true;
}
function toggleBrowserScene(){
  nativeViewSelected=browserSceneActive;
  if(browserSceneActive){
    showRecordedScene('scene');
    if(state?.viewer_available)streamViewMotion();
    return;
  }
  requestBrowserView(state?.viewer_available?{}:{preset:'scene'},true);
}
$('browserSceneToggle').onclick=toggleBrowserScene;
function mergeCamera(command,pending=cameraPending){for(const [key,value] of Object.entries(command)){if(['orbit','pan'].includes(key)&&pending[key])pending[key]=value.map((n,i)=>n+pending[key][i]);else if(key==='zoom'&&pending[key])pending[key]*=value;else pending[key]=value}}
function closeViewSocket(){
  const socket=viewSocket;
  viewSocket=null;
  viewSocketPending={};
  cancelAnimationFrame(viewInputFrame);
  cancelAnimationFrame(viewPaintFrame);
  viewInputFrame=0;viewPaintFrame=0;
  viewPaintPending?.frame.close();
  viewPaintPending=null;
  if(socket&&socket.readyState<2)socket.close();
}
function sendSocketMotion(socket){
  viewInputFrame=0;
  if(viewSocket!==socket||socket.readyState!==1||!Object.keys(viewSocketPending).length)return;
  const motion=viewSocketPending;
  viewSocketPending={};
  socket.send(JSON.stringify({motion}));
}
function paintLatestSocketFrame(result){
  viewPaintPending?.frame.close();
  viewPaintPending=result;
  if(viewPaintFrame)return;
  viewPaintFrame=requestAnimationFrame(()=>{
    viewPaintFrame=0;
    const next=viewPaintPending;
    viewPaintPending=null;
    if(next)paintInspection(next);
  });
}
function streamViewMotion(command={}){
  if(!hardwareView||viewSocketDisabled||cameraBusy)return false;
  if(!viewSocket){
    const endpoint=new URL('/api/view/stream',location.href);
    endpoint.protocol=location.protocol==='https:'?'wss:':'ws:';
    const socket=new WebSocket(endpoint);
    const run=state.run_id;
    socket.binaryType='arraybuffer';
    viewSocket=socket;
    socket.onopen=()=>sendSocketMotion(socket);
    socket.onmessage=async ({data})=>{
      if(viewSocket!==socket)return;
      try{
        const result=await unpackView(data);
        if(viewSocket===socket&&run===state?.run_id&&replayAt===null){
          paintLatestSocketFrame(result);
          socket.send(JSON.stringify({ack:result.frame_id}));
        }else result.frame.close();
      }catch{
        if(viewSocket!==socket)return;
        viewSocketDisabled=true;
        closeViewSocket();
        camera();
      }
    };
    socket.onclose=event=>{
      if(viewSocket!==socket)return;
      const pending=viewSocketPending;
      closeViewSocket();
      if(event.code!==1000){
        viewSocketDisabled=true;
        camera(pending);
      }
    };
  }
  const socket=viewSocket;
  mergeCamera(command,viewSocketPending);
  if(socket.readyState===1&&!viewInputFrame)viewInputFrame=requestAnimationFrame(()=>sendSocketMotion(socket));
  return true;
}
function discardNativeView(){
  cameraGeneration++;
  closeViewSocket();
  clearTimeout(inspectionSettle);
  inspectionSettle=0;
  cameraPending={};
}
function cancelInspection(){
  discardNativeView();
  deactivateBrowserScene();
  followedActor=null;
  inspection=null;
  exploring=false;
  $('explore').setAttribute('aria-pressed','false');
  $('cameraDistance').hidden=true;
  $('viewFrame').hidden=true;
}
function manipulateNativeView(command){
  if(!state?.viewer_available||replayAt!==null)return;
  clearTimeout(inspectionSettle);
  const preview={...command,quality:'preview'};
  if(!streamViewMotion(preview))camera(preview);
  inspectionSettle=setTimeout(()=>{
    inspectionSettle=0;
    const detail={quality:'detail'};
    if(!streamViewMotion(detail))camera(detail);
  },240);
}
function manipulateCamera(command){
  if(browserSceneActive){
    if(command.zoom||command.orbit||command.pan){
      clearTimeout(browserSettle);
      browserSettle=setTimeout(settleBrowserMotion,245);
    }
    mergeCamera(command,browserMotionPending);
    if(!browserMotionFrame)browserMotionFrame=requestAnimationFrame(()=>{
      browserMotionFrame=0;
      const batch=browserMotionPending;
      browserMotionPending={};
      if(browserSceneActive)moveBrowserScene(batch);
    });
    return;
  }
  if(!nativeViewSelected&&!mapView&&requestBrowserView(command))return;
  manipulateNativeView(command);
}
function paintInspection(result){
  inspection=result;
  lastInspectionAt=performance.now();
  mapView=false;
  $('worldMap').hidden=true;
  $('overlay').hidden=false;
  $('mapView').setAttribute('aria-pressed','false');
  exploring=true;
  $('cameraDistance').hidden=false;
  $('cameraDistance').textContent=Math.hypot(...result.camera.eye.map((v,i)=>v-result.camera.target[i])).toFixed(1)+' m';
  if(result.frame){
    const view=$('viewFrame'),frame=result.frame;
    try{
      if(view.width!==frame.displayWidth)view.width=frame.displayWidth;
      if(view.height!==frame.displayHeight)view.height=frame.displayHeight;
      view.getContext('2d',{alpha:false}).drawImage(frame,0,0,view.width,view.height);
      $('overview')._wanted=null;
      $('overview').hidden=true;
      view.hidden=false;
    }finally{frame.close();delete result.frame}
  }else setImage('overview',result.image);
  $('explore').setAttribute('aria-pressed','true');
  $('error').textContent='';
  draw(false);
}
async function camera(command={}){
  if(browserSceneActive){moveBrowserScene(command);return}
  if(!state?.viewer_available||replayAt!==null)return;
  closeViewSocket();
  mergeCamera(command);
  if(cameraBusy)return;
  cameraBusy=true;
  const body=cameraPending,generation=cameraGeneration,run=state.run_id;
  cameraPending={};
  try {
    const result=await renderRequest('/api/view',body);
    if(generation!==cameraGeneration||run!==state?.run_id||replayAt!==null){
      result.frame?.close();
      return;
    }
    paintInspection(result);
  } catch(e) {
    if(generation===cameraGeneration)$('error').textContent=e.message;
  } finally {
    cameraBusy=false;
    if(Object.keys(cameraPending).length)camera();
  }
}
$('explore').onclick=()=>{
  nativeViewSelected=true;
  if(browserSceneActive){cancelInspection();camera();}
  else if(exploring){cancelInspection();refresh();}
  else camera();
};
$('zoomIn').onclick=()=>manipulateCamera({zoom:.75});$('zoomOut').onclick=()=>manipulateCamera({zoom:1.33});$('rotateLeft').onclick=()=>manipulateCamera({orbit:[.3,0]});
$('focusRobot').onclick=()=>{
  if(!state?.frame?.agents?.[selected])return;
  followedActor=selected;
  const command={actor:selected,quality:'detail'};
  if(browserSceneActive||nativeViewSelected||!requestBrowserView(command))camera(command);
};
$('wholeScene').onclick=()=>{
  followedActor=null;
  if(browserSceneActive){moveBrowserScene({preset:'scene'});return;}
  if(!nativeViewSelected&&requestBrowserView({preset:'scene'}))return;
  cancelInspection();
  const d=state?.scene?.cooperation?.director;
  camera(state?.scene?.cooperation?.exploration?.clear_core&&d?{reset:true,focus:d.search_target,distance:Math.hypot(...d.search_eye.map((v,i)=>v-d.search_target[i]))}:{preset:'scene'});
};
$('resetCamera').onclick=()=>{followedActor=null;camera({reset:true,quality:'detail'});};
const vp=$('viewport');
vp.oncontextmenu=e=>e.preventDefault();
vp.ondragstart=e=>e.preventDefault();
vp.addEventListener('wheel',e=>{e.preventDefault();followedActor=null;manipulateCamera({zoom:Math.exp(Math.max(-300,Math.min(300,e.deltaY))*.002)})},{passive:false});
vp.onpointerdown=e=>{if(mapView||e.target.closest('#missionMiniMap'))return;e.preventDefault();pointer={id:e.pointerId,x:e.clientX,y:e.clientY,travel:0,pan:e.button===1||e.button===2||e.shiftKey,select:e.button===0&&!e.shiftKey};vp.setPointerCapture(e.pointerId)};
vp.onpointermove=e=>{
  if(!pointer||pointer.id!==e.pointerId)return;
  const dx=e.clientX-pointer.x,dy=e.clientY-pointer.y;
  pointer.x=e.clientX;pointer.y=e.clientY;pointer.travel+=Math.hypot(dx,dy);
  if(pointer.travel<=4||(!dx&&!dy))return;
  followedActor=null;
  manipulateCamera(pointer.pan?{pan:[-dx/vp.clientWidth,dy/vp.clientHeight]}:{orbit:[-dx*.006,dy*.006]});
};
vp.onpointerup=e=>{
 if(pointer?.id!==e.pointerId)return;
 if(pointer.select&&pointer.travel<=4){
  const rect=vp.getBoundingClientRect(),x=e.clientX-rect.left,y=e.clientY-rect.top;
  const target=$('overlay')._actors?.findLast(mark=>
   (x>=mark.x&&x<=mark.x+mark.width&&y>=mark.y&&y<=mark.y+19)||Math.hypot(x-mark.point[0],y-mark.point[1])<9);
  if(target)chooseActor(target.actor);
 }
 pointer=null;
};vp.onpointercancel=()=>pointer=null;
$('overview').onload=draw;$('sensorImage').onload=()=>{if(state?.images?.lane_evidence)renderLaneEvidence(state?.frame?.cooperation_mission?.vision)};window.onresize=()=>{draw();if(sensorKind==='lidar')drawLidar()};
setInterval(()=>{
  const now=performance.now();
  if(document.hidden){lastTick=now;return}
  if(playing&&replayAt!==null&&state){
    replayAt=Math.min(state.duration,replayAt+(now-lastTick)/1000*Number($('playRate')?.value||1));
    if(replayAt>=state.duration){playing=false;$('play').textContent='播放'}
  }
  lastTick=now;
  if(!inspectionSettle&&!browserSettle&&!cameraBusy){
    const sensorRect=$('sensorPanel').getBoundingClientRect();
    if(now-lastSensorAt>2000&&sensorRect.bottom>0&&sensorRect.top<innerHeight)requestSensor();
    if(!sensorBusy&&!browserSceneActive&&exploring&&state?.phase==='running'&&now-lastInspectionAt>1000){
      if(followedActor||!viewSocket||!streamViewMotion({quality:'detail'}))camera(followedActor?{actor:followedActor}:{});
    }
  }
  warmBrowserScene();
  refresh();
},500);refresh();
$('laneBefore').onclick=()=>{laneEvidenceFrame='incident';renderSensor()};
$('laneLatest').onclick=()=>{laneEvidenceFrame='latest';renderSensor()};
$('laneLive').onclick=()=>{laneEvidenceFrame='live';renderSensor();requestSensor();};

window.addEventListener('scroll',draw,{passive:true});document.addEventListener('visibilitychange',()=>{lastTick=performance.now();if(!document.hidden){lastStatePayload=null;draw();refresh()}});
