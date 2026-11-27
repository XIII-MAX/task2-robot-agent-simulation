'use strict';

const atlasLabels = {
  searching:'分区搜索', locking:'发现与锁定', bidding:'邻域报价', forming:'跨区集合',
  holding:'联合围控', paused:'观测中断 · 联合暂停', reforming:'重新协商 · 更换跟踪者', completed:'联合任务完成',
};
let timelineKey = '', timelineRun = '', lastTimelineKey = '';
let recordedMarkers = [], observedMarkers = new Map(), recentDecisions = new Map();
let timelineSelection = null;
let layerScene = '';
const layerIds = ['coverageLayer','trailsLayer','gridLayer','pairsLayer','linksToggle'];
const layerDefaults = [true,true,true,true,false];
let sceneMode = 'scene', assignmentMode = false, insetRun = '';
let overviewBase = null;
let sectorGrid = null;
let graphPoints = {};
let graphRosterKey = '';

function seekAtlas(time, play = false) {
  if (!state?.frame && !archiveView) return;
  cancelInspection();
  replayAt = Math.max(0, time);
  playing = play;
  lastTick = performance.now();
  $('play').textContent = playing ? '暂停' : '播放';
  refresh();
}

function openArchive() {
  if (!state?.accepted_recording) return;
  archiveView = true;
  seekAtlas(0);
}

function updateArchiveButton() {
  const button=$('archive');
  button.disabled=!state.accepted_recording&&!archiveView;
  button.textContent=archiveView?'退出验收实录':'查看已验收实录';
}

function focusDossier(tab) {
  const open=tab==='trace';
  $('dossierTrace').setAttribute('aria-expanded',String(open));
  $('dossierTrace').textContent=open?'收起':'展开';
  $('dossierEvidence').hidden=!open;
  renderDossier();
}

function renderDossier() {
  const root = $('dossierEvidence');
  if (root.hidden) return;
  const actor = state?.actors[selected];
  const positionAtTime = state?.frame?.agents?.[selected]?.position;
  const decision = actor?.decision;
  const receipt = decision?.model_receipt;
  const lastMessage = state?.communications?.findLast(m => m.source === selected || m.destination === selected);
  const rows = [
    ['仿真位姿', positionAtTime ? position(positionAtTime) : '当前时刻暂无位姿'],
    ['当前任务', $('taskTarget').textContent || actorStatus(actor)],
    ['模型公开动作说明', decision?.explanation || '当前时刻暂无决策回执'],
    ['执行反馈', [$('tool').textContent, $('feedback').textContent].filter(Boolean).join(' · ')],
    ['最近一条相关消息', lastMessage ? `${lastMessage.source} → ${lastMessage.destination} · ${lastMessage.text}` : '当前消息窗口内暂无投递'],
  ];
  if (receipt) rows.splice(3, 0, ['模型响应回执', `${receipt.provider || '模型'} · ${Number(decision.sim_time).toFixed(1)} s · ${receipt.response_id || '无响应编号'}`]);
  const key = JSON.stringify(rows);
  if (key === root.dataset.key) return;
  root.dataset.key = key;
  root.replaceChildren(...rows.map(([title, value]) => {
    const item = document.createElement('div');
    const label = document.createElement('h3');
    const body = document.createElement('p');
    label.textContent = title;
    body.textContent = value;
    item.append(label, body);
    return item;
  }));
}

function visibleMessages(age = 12, includeHandoff = false) {
  const time = state?.frame?.sim_time;
  if (!Number.isFinite(time)) return [];
  const edges = new Map();
  const handoffs = new Map();
  for (const message of state.communications || []) {
    if (message.sim_time > time) continue;
    const maintenance = message.id?.startsWith('maintenance:');
    if (!maintenance && !(includeHandoff && message.patrol_pair) && time - message.sim_time > age) continue;
    for (const destination of message.recipients || [message.destination]) {
      if (message.source === destination) continue;
      const edge = {...message, destination};
      if ((maintenance || message.patrol_pair) && includeHandoff) handoffs.set(`${message.source}:${destination}`, edge);
      if (time - message.sim_time <= age) edges.set(`${message.source}:${destination}`, edge);
    }
  }
  const selected = new Map([...edges].slice(-14));
  for (const [key, edge] of handoffs) selected.set(key, edge);
  return [...selected.values()].sort((a,b) => a.sim_time - b.sim_time);
}

function linkColor(message) {
  if (message.id?.startsWith('maintenance:')) return '#e9ebed';
  if (/^(ABORT|FAULT|STOP)/.test(message.text)) return '#f05d53';
  return '#e9ebed';
}

function drawArc(context, from, to, color, bend = .18, dashed = false) {
  const dx = to[0] - from[0], dy = to[1] - from[1];
  const x = (from[0] + to[0]) / 2 - dy * bend;
  const y = (from[1] + to[1]) / 2 + dx * bend;
  context.strokeStyle = color;
  context.setLineDash(dashed ? [5, 5] : []);
  context.beginPath();
  context.moveTo(...from);
  context.quadraticCurveTo(x, y, ...to);
  context.stroke();
  context.setLineDash([]);
  const angle = Math.atan2(to[1] - y, to[0] - x);
  context.beginPath();
  context.moveTo(to[0] - 8*Math.cos(angle-.35),to[1] - 8*Math.sin(angle-.35));
  context.lineTo(...to);
  context.lineTo(to[0] - 8*Math.cos(angle+.35),to[1] - 8*Math.sin(angle+.35));
  context.stroke();
}

window.atlasDrawLinks = (context, project, agents, [x,y,w,h]) => {
  const links = atlasLayerEnabled('linksToggle') ? visibleMessages(5).slice(-7) : [];
  const time = state.frame.sim_time;
  const target = state.frame.cooperation_mission?.target?.position;
  const base = window.atlasSceneBase?.();
  const point = actor => {
    const p = agents?.[actor]?.position;
    if (!p) return null;
    return project((base||target) && actor.startsWith('U') ? [p[0],p[1],base?.camera.target[2]??target[2]] : p);
  };
  context.save();
  context.beginPath();context.rect(x,y,w,h);context.clip();
  if (atlasLayerEnabled('pairsLayer')) {
    context.globalAlpha = .62;
    context.strokeStyle = '#e9ebed';
    context.setLineDash([3,5]);
    for (const pair of state.scene?.cooperation?.exploration?.patrol_pairs || []) {
      const a = point(pair.air), b = point(pair.ground);
      if (!a || !b) continue;
      context.beginPath();context.moveTo(...a);context.lineTo(...b);context.stroke();
    }
    context.setLineDash([]);
  }
  for (const message of links) {
    const from = point(message.source), to = point(message.destination);
    if (!from || !to || Math.hypot(from[0]-to[0],from[1]-to[1]) < 6) continue;
    context.globalAlpha = .35 + .65 * (1-(time-message.sim_time)/5);
    context.lineWidth = /^(COMMIT|ACK|READY)/.test(message.text) ? 2.3 : 1.5;
    drawArc(context, from, to, linkColor(message), -.19, /^(PROPOSE|CFP)/.test(message.text));
  }
  context.restore();
};

window.atlasDrawDeployment = (context, project, [x,y,w,h]) => {
  const mission = state?.frame?.cooperation_mission?.maintenance;
  if (!['dispatching','deploying'].includes(mission?.phase)) return;
  if (state.frame.camera?.director_focus !== 'maintenance') return;
  context.save();
  context.font = '600 13px sans-serif';
  for (const [actor, position] of Object.entries(mission.deployment_anchors)) {
    const point = project(position);
    if (!point || point[0] < x+12 || point[0] > x+w-12 || point[1] < y+15 || point[1] > y+h-16) continue;
    const [px, py] = point;
    const label = actor === 'H1' ? 'H1 入场点' : 'Franka 抓取工位';
    const side = actor === 'H1' ? -1 : 1;
    const width = context.measureText(label).width + 18;
    const left = Math.max(x+5, Math.min(px + (side<0 ? -width-22 : 22), x+w-width-5));
    const top = Math.max(y+5, py-38);
    context.strokeStyle = '#ffc47c';context.lineWidth = 2;
    context.beginPath();context.arc(px,py,7,0,2*Math.PI);context.stroke();
    context.beginPath();context.moveTo(px,py-8);context.lineTo(left+width/2,top+22);context.stroke();
    context.fillStyle = '#132535';context.fillRect(left,top,width,22);context.strokeRect(left,top,width,22);
    context.fillStyle = '#ffdcac';context.fillText(label,left+9,top+15);
  }
  context.restore();
};

function graphNodeKind(id) {
  return maintenanceActor(id) ? 'reserve' : id.startsWith('U') ? 'air' : 'ground';
}

const graphNodeColor = {fault:'#f05d53',waiting:'#e9a53a',normal:'#e9ebed'};

function renderGraphRoster(ids, rows, live) {
  const roster=$('graphRoster');
  const slots=rows ? rows.flat() : ids;
  const key=JSON.stringify([slots,live,Boolean(rows)]);
  if (key!==graphRosterKey) {
    graphRosterKey=key;
    roster.toggleAttribute('data-paired',Boolean(rows));
    roster.replaceChildren(...slots.map(actor => {
      if (!actor) return document.createElement('span');
      const button=document.createElement('button');
      button.type='button';
      button.dataset.actor=actor;
      button.disabled=!live.includes(actor);
      button.title=actor+' · '+actorLabel(actor);
      const symbol=document.createElement('span');
      symbol.className='graph-node-symbol';
      symbol.dataset.kind=graphNodeKind(actor);
      symbol.setAttribute('aria-hidden','true');
      button.append(symbol,actor);
      button.onclick=()=>chooseActor(actor);
      return button;
    }));
  }
  for (const button of roster.querySelectorAll('button')) {
    const actor=button.dataset.actor;
    const pressed=String(actor===selected);
    if (button.getAttribute('aria-pressed')!==pressed) button.setAttribute('aria-pressed',pressed);
    const color=graphNodeColor[actorHealth(state.actors[actor])]||graphNodeColor.normal;
    if (button.style.getPropertyValue('--node-stroke')!==color) button.style.setProperty('--node-stroke',color);
  }
}

function drawGraph() {
  const canvas = $('graphCanvas');
  if ($('network').hidden || !visibleCanvas(canvas)) return;
  const w = canvas.clientWidth, h = canvas.clientHeight, context = canvasContext(canvas,w,h);
  const live = Object.keys(state?.actors || {});
  const deployment = state?.frame?.cooperation_mission?.maintenance;
  const pairs = state?.scene?.cooperation?.exploration?.patrol_pairs ?? [];
  const waiting = ['dispatching','deploying'].includes(deployment?.phase);
  const ids = [...new Set([...live, ...(waiting ? Object.keys(deployment.deployment_anchors ?? {}) : [])])].sort();
  const pairedActors=new Set(pairs.flatMap(({air,ground})=>[air,ground]));
  const pairedLayout=pairs.length>0&&ids.every(id=>pairedActors.has(id)||maintenanceActor(id));
  const rows=pairedLayout ? pairs.map(({air,ground})=>[air,ground].map(id=>ids.includes(id)?id:null))
    .filter(row=>row.some(Boolean)) : null;
  if (rows && ids.some(maintenanceActor)) rows.push(['H1','M1'].map(id=>ids.includes(id)?id:null));
  renderGraphRoster(ids,rows,live);
  if (!ids.length) { graphPoints = {};return; }
  if (pairedLayout) {
    const reinforcements = ids.filter(id=>id==='H1'||id==='M1');
    const gap = (h-(reinforcements.length ? 104 : 59))/Math.max(1,pairs.length-1);
    graphPoints = {};
    pairs.forEach((pair,index) => {
      const y=26+gap*index;
      if (ids.includes(pair.air)) graphPoints[pair.air]=[w*.23,y];
      if (ids.includes(pair.ground)) graphPoints[pair.ground]=[w*.77,y];
    });
    reinforcements.forEach(id=>{graphPoints[id]=[w*(id==='H1' ? .23 : .77),h-30];});
    context.setLineDash([3,4]);
    context.strokeStyle='#586e7e';
    for (const pair of pairs) {
      if (!graphPoints[pair.air]||!graphPoints[pair.ground]) continue;
      context.beginPath();
      context.moveTo(...graphPoints[pair.air]);
      context.lineTo(...graphPoints[pair.ground]);
      context.stroke();
    }
    context.setLineDash([]);
  } else {
    const rx = Math.max(12,w/2-38), ry = Math.max(12,h/2-30);
    graphPoints = Object.fromEntries(ids.map((id,index) => {
      const angle = index * Math.PI*2 / ids.length - Math.PI/2;
      return [id,[w/2+rx*Math.cos(angle),h/2+ry*Math.sin(angle)]];
    }));
  }
  const contract = state.frame?.cooperation_mission?.proposal;
  const tracker = contract?.members?.tracker;
  context.lineWidth = 1.3;
  if (tracker && graphPoints[tracker]) {
    for (const actor of Object.values(contract.members)) {
      if (actor !== tracker && graphPoints[actor]) drawArc(context,graphPoints[tracker],graphPoints[actor],'#e4af6b',0,true);
    }
  }
  const latestLinks = new Map();
  for (const message of visibleMessages(12, true).reverse()) {
    if (!graphPoints[message.source] || !graphPoints[message.destination]) continue;
    const key = [message.source,message.destination].sort().join(':');
    if (!latestLinks.has(key)) latestLinks.set(key,message);
  }
  const involvesSelection = message => message.source===selected || message.destination===selected;
  const links = [...latestLinks.values()];
  const adjacentLinks = links.filter(involvesSelection).slice(0,4);
  const contextLinks = links.filter(message=>!involvesSelection(message)).slice(0,5);
  for (const message of [...contextLinks,...adjacentLinks]) {
    context.globalAlpha = involvesSelection(message) ? .95 : .38;
    drawArc(context,graphPoints[message.source],graphPoints[message.destination],linkColor(message),.09);
  }
  context.globalAlpha = 1;
  for (const [id,[x,y]] of Object.entries(graphPoints)) {
    const kind=graphNodeKind(id),r=id===selected ? 12 : 9;
    context.fillStyle = id === selected ? '#3a4047' : '#16191c';
    const health = actorHealth(state.actors[id]);
    context.strokeStyle = graphNodeColor[health]||graphNodeColor.normal;
    context.lineWidth = id === selected ? 2.7 : 1.5;
    context.setLineDash(live.includes(id) ? [] : [3,3]);
    context.beginPath();
    if (kind==='air') { context.moveTo(x,y-r);context.lineTo(x+r,y);context.lineTo(x,y+r);context.lineTo(x-r,y);context.closePath(); }
    else if (kind==='reserve') context.arc(x,y,r,0,2*Math.PI);
    else context.rect(x-r,y-r,2*r,2*r);
    context.fill();context.stroke();
    context.setLineDash([]);
    context.fillStyle='#edf4fa';context.font='600 12px monospace';context.textAlign='center';context.fillText(id,x,y+r+14);
  }
}

function eventTime(value) {
  return typeof value === 'number' && Number.isFinite(value) ? value : null;
}

function activeTarget() {
  const frame = state?.frame;
  const mission = frame?.cooperation_mission;
  const target = mission?.vision?.incident || mission?.target || frame?.incident_mission?.incident;
  if (!target || target.active===false || ['unverified','resolved','contained','isolated','cleared'].includes(target.status) ||
      mission?.vision?.phase === 'verified' || mission?.phase === 'completed') return null;
  return {id:target.id || 'T1', actor:target.observer || target.detected_by || target.assigned_actor || mission?.roles?.tracker,
    time:eventTime(target.detected_at) ?? eventTime(target.sim_time)};
}

function timelineEntries(frame) {
  const mission = frame?.cooperation_mission;
  const add = (lane, label, actor, time) => {
    if (eventTime(time) === null) return;
    const key = JSON.stringify([lane,label,actor]);
    if(!observedMarkers.has(key))observedMarkers.set(key,{lane,label,actor,time});
  };
  if (!frame) return;
  add('task','任务开始','',0);
  for (const pair of mission?.paired_patrol?.pairs || []) {
    add('task',pair.id+' 空中回报',pair.air,pair.air_report?.received_at);
    add('task',pair.id+' 地面确认',pair.ground,pair.ground_report?.received_at);
  }
  const target = activeTarget();
  if (target) add('alert',target.id+' 待处置',target.actor,target.time ?? frame.sim_time);
  const vision = mission?.vision, maintenance = mission?.maintenance;
  const incident = vision?.incident;
  if (incident) add('alert',(incident.id || 'A1')+' 视觉识别',incident.observer,incident.sim_time ?? incident.detected_at);
  for (const actor of ['H1','M1']) {
    const action = state.actors?.[actor]?.action;
    if (action?.status==='succeeded') add('action',names[action.skill]||action.skill,actor,action.sim_time ?? action.finished_at);
  }
  if (vision?.phase==='verified') add('task','复验放行',vision.scout,mission.continuous_patrol?.resumed_at ?? vision.verified_at ?? frame.sim_time);
  if (missionFailure()?.maintenance?.error) add('fault','复验或增援失败','H1',state.duration);
  if (maintenance?.h1_confirmed) add('action','H1 复检','H1',maintenance.h1_confirmation?.sim_time);
}

function renderTimeline() {
  const max = Math.max(1,state.duration || 0);
  const markers = [...new Map([...observedMarkers.values(),...recordedMarkers].map(m=>
    [JSON.stringify([m.lane,m.label,m.actor,m.time]),m])).values()].sort((a,b)=>a.time-b.time);
  const key = JSON.stringify([max,selected,state.phase,markers]);
  if (key===lastTimelineKey) return;
  lastTimelineKey = key;
  $('axisTicks').replaceChildren(...Array.from({length:5},(_,index)=>{
    const tick=document.createElement('span');tick.style.left=index*25+'%';
    tick.textContent=formatTime(max*index/4);return tick;
  }));
  $('timeTracks').replaceChildren(...markers.map(marker=>{
    const button = document.createElement('button');
    button.type='button';button.className='event-marker';button.dataset.lane=marker.lane;
    button.textContent=marker.lane==='alert'?'◎':marker.lane==='fault'?'✕':'•';
    button.style.left=Math.min(99.6,100*marker.time/max)+'%';
    button.title=marker.time.toFixed(1)+' s · '+marker.label+(marker.actor?' · '+marker.actor:'');
    if(marker.label==='任务开始'||marker.lane==='alert'||marker.lane==='fault'||marker.label==='复验放行'){
      button.dataset.label=marker.label;
      button.toggleAttribute('data-tail',marker.time>max*.83);
    }
    button.setAttribute('aria-label',button.title);
    if(marker.actor&&marker.actor===selected)button.setAttribute('aria-current','true');
    button.disabled=!state.frame||['running','starting','stopping'].includes(state.phase);
    button.onclick=()=>{
      timelineSelection=marker.actor||null;
      seekAtlas(Math.min(state.duration,marker.time+.7));
    };
    return button;
  }));
}

async function loadTimeline() {
  const run = state.run_id;
  if (run!==timelineRun) {
    timelineRun=run;recordedMarkers=[];observedMarkers.clear();recentDecisions.clear();lastTimelineKey='';
  }
  timelineEntries(state.frame);
  renderTimeline();
  const key = JSON.stringify([run,state.phase,archiveView]);
  if (key===timelineKey || !run || !['completed','stopped'].includes(state.phase)) return;
  timelineKey=key;
  try {
    const response=await fetch('/api/timeline'+(archiveView?'?recorded=1':''));
    if(!response.ok) return;
    const data=await response.json();
    if(timelineKey!==key || data.run_id!==run) return;
    recordedMarkers=(data.markers||[]).filter(marker=>eventTime(marker.time)!==null)
      .map(marker=>/断链|失联|暂停|失败/.test(marker.label)?{...marker,lane:'fault'}:marker);
    renderTimeline();
  } catch { /* Existing snapshot events remain usable. */ }
}

function syncLayers() {
  const id=$('sceneSelect').value;
  if(id===layerScene)return;
  layerScene=id;
  let saved=[];
  try { saved=JSON.parse(localStorage.getItem('atlas-layers:'+id)||'[]'); } catch {}
  layerIds.forEach((name,index)=>$(name).setAttribute('aria-pressed',String(saved[index]??layerDefaults[index])));
}

function atlasLayerEnabled(id) { return $(id)?.getAttribute('aria-pressed')==='true'; }
window.atlasLayerEnabled=atlasLayerEnabled;
for(const id of layerIds) $(id).onclick=()=>{
  $(id).setAttribute('aria-pressed',String(!atlasLayerEnabled(id)));
  try { localStorage.setItem('atlas-layers:'+layerScene,JSON.stringify(layerIds.map(atlasLayerEnabled))); } catch {}
  draw();
};

window.atlasDrawMapCoverage = (context, project, search) => {
  if(!atlasLayerEnabled('coverageLayer'))return;
  const tiles=state.scene?.cooperation?.exploration?.clear_core?.tiles||[];
  const visited=search.sectors?.filter(sector=>search.visited?.[sector.id])||[];
  context.save();
  for(const tile of tiles){
    const [x0,x1,y0,y1]=tile.bounds;
    const a=project([x0,y1]), b=project([x1,y0]);
    const seen=visited.some(({position:[x,y]})=>x>=x0&&x<x1&&y>=y0&&y<y1);
    context.fillStyle=seen?'#657171':'rgb(7 12 16 / .68)';
    context.fillRect(a[0],a[1],b[0]-a[0],b[1]-a[1]);
    if(seen){context.strokeStyle='#e9ebed';context.strokeRect(a[0],a[1],b[0]-a[0],b[1]-a[1]);}
  }
  context.restore();
};

function renderPairStrip(frame) {
  const patrol=frame?.cooperation_mission?.paired_patrol;
  const pairs=patrol?.pairs||state.scene?.cooperation?.exploration?.patrol_pairs||[];
  const root=$('pairStrip');
  const key=JSON.stringify([selected,pairs.map(p=>[p.id,!!p.air_report,!!p.ground_arrival,!!p.ground_report])]);
  if(root.dataset.key===key)return;
  root.dataset.key=key;
  root.replaceChildren(...pairs.map(pair=>{
    const button=document.createElement('button');button.type='button';
    const label=pair.id+' '+pair.air+' + '+pair.ground;
    const steps=[!!pair.air_report,!!pair.ground_arrival,!!pair.ground_report];
    const group=document.createElement('strong');group.textContent=pair.id;
    button.append(group,pair.air+' + '+pair.ground);
    button.setAttribute('aria-label',label+'，'+steps.filter(Boolean).length+' / 3 步完成');
    button.setAttribute('aria-pressed',String([pair.air,pair.ground].includes(selected)));
    steps.forEach(done=>{const step=document.createElement('i');step.toggleAttribute('data-done',done);step.setAttribute('aria-hidden','true');button.append(step);});
    const stage=document.createElement('span');stage.className='pair-state';
    stage.textContent=steps[2]?'已确认':steps[1]?'待确认':steps[0]?'赴点中':'待回报';
    stage.toggleAttribute('data-pending',steps[0]&&!steps[2]);button.append(stage);
    button.onclick=()=>chooseActor(pair.ground_report||pair.air_report?pair.ground:pair.air);
    return button;
  }));
}

function drawOpsStatus(frame) {
  const stats=frame?.search_mission;
  const agents=Object.values(state.actors||{});
  const target=activeTarget();
  const needsAttention=agents.filter(actor=>actorHealth(actor)!=='normal').length;
  const done=stats?.visited_count ?? state.patrol?.visited;
  const total=stats?.total ?? state.patrol?.total;
  $('opsCoverage').textContent=total&&Number.isFinite(done)?Math.round(done/total*100)+'% · '+done+'/'+total:'—';
  $('opsCoverageProgress').max=total||1;
  $('opsCoverageProgress').value=Number.isFinite(done)?done:0;
  $('opsFleet').textContent=agents.length+' / '+(Math.max(agents.length,state.scene?.cooperation?.exploration?.patrol_pairs?.length*2||0));
  $('opsAttention').textContent=needsAttention?'▲ '+needsAttention:'0';
  $('opsAttention').toggleAttribute('data-active',needsAttention>0);
  $('opsTargets').textContent=target?'◎ 1':'0';
  $('opsTargets').toggleAttribute('data-active',!!target);
  $('opsTime').textContent=frame?formatTime(frame.sim_time):'—';
  $('timelineClock').textContent=formatTime(frame?.sim_time||0);
  const patrol=frame?.cooperation_mission?.paired_patrol;
  const configured=state.scene?.cooperation?.exploration?.patrol_pairs?.length||0;
  const patrolIsBack=frame?.cooperation_mission?.continuous_patrol?.resumed_at!=null;
  const h1=frame?.cooperation_mission?.maintenance?.continuing_patrol;
  const running=state.phase==='running'||state.replay;
  $('opsTaskPhase').toggleAttribute('data-continuing',patrolIsBack&&running);
  $('opsTaskPhase').textContent=patrolIsBack?(running?'机队持续巡检':'巡检已停止'):configured?'空地联合巡检':(!$('cooperationMission').hidden&&$('cooperationPhase').textContent)||phases[state.phase]||'等待场景';
  $('pairSummary').textContent=configured?'每组三步：回报 → 到点 → 确认 · '+(patrol?.confirmed||0)+' / '+configured+' 组完成':'';
  const h1State={patrolling:'H1 通道巡检',yielding:'H1 正在让行',awaiting_agent:'H1 等待巡检授权',failed:'H1 安全停步'}[h1?.phase];
  $('opsReserve').textContent=patrolIsBack&&running?(h1State?h1State+' · Franka 已收工':'通道已复验 · 机队继续巡检'):!$('maintenanceStatus').hidden&&$('maintenancePhase').textContent || '待命 H1 人形 · Franka 机械臂';
  $('opsReserve').hidden=!state.scene?.vision_maintenance && $('maintenanceStatus').hidden;
  renderPairStrip(frame);
  const alert=$('fleetAlert');
  alert.hidden=!target;
  const alertKey=target?JSON.stringify(target):'';
  if(alert.dataset.key!==alertKey){
    alert.dataset.key=alertKey;alert.replaceChildren();
    if(target){
      const button=document.createElement('button');button.type='button';
      button.textContent='◎ '+target.id+' 待处置'+(target.actor?' · '+target.actor:'');
      button.onclick=()=>{if(target.actor)chooseActor(target.actor);};
      alert.append(button);
    }
  }
  const count=state.communications?.length||0;
  $('opsCommsCount').textContent=count?'最近 '+count+' 条 · 最大扇出 4':'暂无消息';
  $('agentComms').toggleAttribute('data-empty',!count);
}

function renderActorMetrics(frame) {
  const actor=state.actors?.[selected];
  const physical=frame?.agents?.[selected];
  const pair=state.scene?.cooperation?.exploration?.patrol_pairs?.find(item=>item.air===selected||item.ground===selected);
  const device=deviceTelemetry(selected);
  const messages=state.communications||[];
  const related=messages.filter(m=>m.source===selected||(m.recipients||[m.destination]).includes(selected));
  const neighbors=Array.from(new Set(related.flatMap(m=>[m.source,...(m.recipients||[m.destination])]).filter(id=>id&&id!==selected)));
  const renderList=(id,rows)=>{
    const root=$(id),key=JSON.stringify(rows);
    if(root.dataset.key===key)return;
    root.dataset.key=key;
    root.replaceChildren(...rows.map(([label,value])=>{
      const cell=document.createElement('div'),head=document.createElement('dt'),body=document.createElement('dd');
      head.textContent=label;body.textContent=value;body.title=value;cell.append(head,body);return cell;
    }));
  };
  renderList('actorDetails',[
    ['角色',roleNames[actor?.cooperation?.role]||actor?.task?.mission||'—'],
    ['配对',pair?(pair.air===selected?pair.ground:pair.air)+'（'+pair.id+'）':'—'],
    ['分区',actor?.cooperation?.search?.goal||actor?.task?.task_id||'—'],
  ]);
  renderList('actorMetrics',[
    ['电量',device.battery],['新鲜度',device.age],
    ['通信邻居',neighbors.length?String(neighbors.length):'—'],
    ['仿真高度',physical?.position?.[2]!=null?physical.position[2].toFixed(1):'—'],
  ]);
  $('agentShape').textContent=selected?.startsWith('U')?'◆':selected?'■':'';
  $('actorStatus').dataset.health=actorHealth(actor);
  $('opsNeighborHint').textContent=neighbors.length?neighbors.slice(0,4).join('、'):'暂无相关通信';
  const error=actor?.error||missionFailure()?.maintenance?.error;
  $('opsLogHint').textContent=error?'需关注':'暂无异常';
  $('opsAgentLog').textContent=error?String(error):'当前设备无异常回执';
  for(const [id,entry] of Object.entries(state.actors||{})){
    if(state.replay||!entry.decision?.explanation)continue;
    const latest=recentDecisions.get(id)||[];
    if(latest[0]?.sim_time!==entry.decision.sim_time)recentDecisions.set(id,[entry.decision,...latest].slice(0,2));
  }
  const decisions=state.replay?[actor?.decision].filter(Boolean):recentDecisions.get(selected)||[];
  const entries=decisions.filter(decision=>decision.explanation).map(d=>[d.sim_time,d.explanation]);
  if(entries.length<2&&actor?.action){entries.push([actor.action.sim_time,$('tool').textContent+' · '+$('feedback').textContent]);}
  const root=$('recentReceipts'), receipted=JSON.stringify(entries);
  if(root.dataset.key===receipted)return;
  root.dataset.key=receipted;
  root.replaceChildren(...entries.map(([time,detail])=>{
    const row=document.createElement('p'), stamp=document.createElement('time');
    if(eventTime(time)!==null)stamp.textContent=time.toFixed(1)+' s';
    row.append(stamp,detail);row.title=detail;return row;
  }));
  if(!entries.length)root.textContent='尚无决策或执行回执';
}

function renderCameraWall() {
  const root = $('wallViews');
  if (!$('cameraWall').open) return;
  const entries = Object.entries(state?.images || {}).filter(([id]) => state?.actors[id]);
  const key = JSON.stringify([state?.frame?.sim_time,entries]);
  if (root.dataset.key === key) return;
  root.dataset.key = key;
  if (!entries.length) {root.textContent='当前时刻没有已记录的机载相机帧。';return;}
  root.replaceChildren(...entries.map(([actor,url]) => {
    const button = document.createElement('button');button.type='button';
    const image = document.createElement('img');image.src=url;image.alt=actor+' 原生相机';
    const label = document.createElement('span');label.textContent=`${actor} · ${state.frame.sim_time.toFixed(1)} s`;
    button.append(image,label);button.onclick=()=>{chooseActor(actor);focusDossier('sense');};return button;
  }));
}

function renderTaskBoard() {
  if (!$('taskBoard').open) return;
  const root = $('boardLanes');
  const mission = state?.frame?.cooperation_mission;
  const grouped = {'待命':[], '协商与就位':[], '执行中':[], '暂停或受阻':[], '完成':[]};
  for (const [id, actor] of Object.entries(state?.actors || {})) {
    const phase = actor.cooperation?.phase;
    const label = actorStatus(actor);
    const role = roleNames[actor.cooperation?.role] || actor.cooperation?.search?.goal || '';
    const column = state.phase === 'completed' && !state.replay || mission?.phase==='completed' ? (actor.cooperation?.role || !actor.cooperation ? '完成' : '待命')
      : actor.error || phase === 'paused' || ['failed','rejected','timeout','canceled'].includes(actor.action?.status) ? '暂停或受阻'
      : ['offering','awaiting_acceptance','preparing','synchronizing','coordinating','awaiting_model'].includes(phase) || actor.pending ? '协商与就位'
      : actor.action?.status==='running' || phase==='searching' ? '执行中'
      : actor.action?.status==='succeeded' ? '完成' : '待命';
    grouped[column].push([id,label,role]);
  }
  const key = JSON.stringify([grouped,selected]);
  if (root.dataset.key === key) return;
  root.dataset.key = key;
  root.replaceChildren(...Object.entries(grouped).map(([column, rows]) => {
    const lane = document.createElement('section');
    const title = document.createElement('h3');title.textContent=`${column} · ${rows.length}`;lane.append(title);
    for (const [id, label, role] of rows) {
      const button = document.createElement('button');button.type='button';
      button.textContent=[id,label,role].filter(Boolean).join(' · ');
      button.setAttribute('aria-pressed',String(selected===id));button.onclick=()=>chooseActor(id);
      lane.append(button);
    }
    return lane;
  }));
}

function renderMissionStages(frame) {
  const root = $('atlasStages');
  const mission = frame?.cooperation_mission;
  root.hidden = !state?.scene?.vision_maintenance;
  if (root.hidden) return;
  const failure = missionFailure();
  const vision = failure?.vision ?? mission?.vision;
  const maintenance = failure?.maintenance ?? mission?.maintenance;
  const patrol = mission?.paired_patrol;
  const patrolOngoing = !!patrol && patrol.confirmed < patrol.total;
  const maintenanceStages = {dispatching:2,deploying:2,starting:2,approach:3,pick_pending:3,relocating:4,verify:5,traversing:5,released:5};
  const failedStage = maintenance?.error
    ? (maintenance.grasp_verified ? 5 : maintenance.h1_confirmed ? 4 : maintenance.active_actors?.length ? 3 : 2)
    : undefined;
  const stage = failedStage ?? (vision?.phase==='verified' ? 6 : vision?.phase==='clear_lane' ? 1 :
    (vision?.phase==='verifying' ? 5 : maintenanceStages[maintenance?.phase]) ??
    (vision?.phase==='inspecting' || vision?.phase==='failed' ? 1 : vision?.phase==='responding' ? 2 : 0));
  const error = !!(vision?.error || maintenance?.error);
  const key = `${stage}:${error}:${vision?.phase}:${patrolOngoing}`;
  if (root.dataset.key===key) return;
  root.dataset.key=key;
  Array.from(root.children).forEach((item,index)=>{
    const active=index===stage;
    item.dataset.state=active&&error ? 'error' : index===0&&stage>0&&patrolOngoing ? 'ongoing'
      : index<stage||active&&vision?.phase==='clear_lane' ? 'done' : 'waiting';
    if (active&&vision?.phase!=='clear_lane') item.setAttribute('aria-current','step');
    else item.removeAttribute('aria-current');
  });
}

window.atlasRefresh = () => {
  if (!state) return;
  const currentScene = $('sceneSelect').querySelector('option[value=default]');
  const sceneId = state.scene?.scene_id;
  if (currentScene && sceneId && currentScene.textContent !== sceneId + ' · 当前场景') {
    currentScene.textContent = sceneId + ' · 当前场景';
  }
  if ($('commandPalette').open) updateActorCommand();
  if (document.body.dataset.phase !== state.phase) document.body.dataset.phase = state.phase;
  updateArchiveButton();
  $('atlasMode').textContent = state.replay || archiveView ? 'SIM / 实录回放' : state.phase==='running' ? 'SIM / 在线任务' : state.phase==='completed' ? 'SIM / 已完成' : 'SIM / 待命';
  document.body.toggleAttribute('data-replaying',replayAt!==null);
  $('play').toggleAttribute('data-playing',playing);
  $('play').setAttribute('aria-label',playing?'暂停':'播放');
  $('sensorStamp').title=$('sensorStamp').textContent;
  $('playRate').hidden = false;
  $('runPause').disabled = replayAt===null;
  $('runPause').textContent=replayAt===null?'暂停任务':playing?'暂停回放':'继续回放';
  $('runPause').title=replayAt===null?'当前仿真接口未提供任务暂停':'切换实录播放状态';
  $('live').textContent = archiveView ? '返回控制台' : '返回最新';
  syncLayers();
  const frame = state.frame;
  if(timelineSelection&&state.replay){
    const id=timelineSelection;timelineSelection=null;
    if(state.actors[id]&&selected!==id){chooseActor(id);return;}
  }
  renderMissionStages(frame);drawOpsStatus(frame);
  const search = frame?.search_mission;
  const phase = frame?.cooperation_mission?.phase;
  const resumed = frame?.cooperation_mission?.continuous_patrol?.resumed_at != null;
  $('stagePulse').hidden = !frame;
  $('pulsePhase').textContent = search?.total?(resumed?'巡检覆盖':'分区搜索'):atlasLabels[phase]||phases[state.phase]||'场景态势';
  $('pulseCoverage').textContent = search?.total ? search.visited_count+' / '+search.total : '';
  $('pulsePercent').textContent = search?.total ? Math.round(search.visited_count/search.total*100)+'%' : '';
  $('pulseProgress').hidden=!search?.total;
  $('pulseProgress').max=search?.total||1;$('pulseProgress').value=search?.visited_count||0;
  const coverage = search?.observation_coverage;
  $('pulseFleet').textContent = coverage
    ? '估计可见探针 · 空中 '+coverage.aerial.observed+'/'+coverage.aerial.probes+' · 地面 '+coverage.ground.observed+'/'+coverage.ground.probes
    : search?.total ? '亮区为已搜索分区，暗区为待搜索分区' : Object.keys(state.actors).length+' 台在场';
  const direction = sceneMode==='director' && !exploring && !mapView;
  $('director').setAttribute('aria-pressed', String(direction));
  $('sceneMode').setAttribute('aria-pressed',String(sceneMode==='scene'&&$('network').hidden));
  loadMapInset(frame);
  updateAssignments();
  const caption = $('directorCaption');
  caption.hidden = !direction || !frame || !atlasLabels[phase];
  const focus = frame?.camera?.director_focus;
  const pair = frame?.camera?.director_pair;
  const h1Patrol=frame?.cooperation_mission?.maintenance?.continuing_patrol;
  caption.textContent = focus==='maintenance' && ['patrolling','yielding'].includes(h1Patrol?.phase) ? 'H1 已清通道巡检 · 实际检查点 '+h1Patrol.visits : focus==='maintenance' ? (frame?.cooperation_mission?.vision?'A1 处置现场 · H1 与 Franka':'T1 处置现场 · H1 与 Franka') :
      pair ? `${pair.id} 空地巡检 · ${pair.air} / ${pair.ground} · ◇ 无人机地面投影` :
      `${atlasLabels[phase] || ''}${focus && focus!=='joint_team' ? ' · '+focus+' 所在分区' : ''}`;
  loadTimeline();renderActorMetrics(frame);renderDossier();drawGraph();renderCameraWall();renderTaskBoard();
};

$('archive').onclick = () => {
  if (archiveView) $('live').click();
  else openArchive();
};
$('fleetSearch').oninput = renderActors;
$('dossierSense').onclick = () => focusDossier('sense');
$('dossierTrace').onclick = () => focusDossier($('dossierEvidence').hidden?'trace':'sense');
$('taskTab').onclick = () => focusDossier('trace');
$('sensorTab').onclick = () => focusDossier('sense');
$('cameraWall').ontoggle = renderCameraWall;
$('taskBoard').ontoggle = renderTaskBoard;
function setGraph(open) {
  $('network').hidden=!open;
  $('graphToggle').setAttribute('aria-pressed',String(open));
  $('sceneMode').setAttribute('aria-pressed',String(!open&&sceneMode==='scene'));
  document.querySelector('.stage-content').classList.toggle('split',open);
  requestAnimationFrame(()=>{drawGraph();draw();});
}
$('graphToggle').onclick=()=>setGraph($('network').hidden);
$('openAgentGraph').onclick=()=>setGraph(true);
$('frameFit').onclick = () => {
  const viewport = $('viewport');
  const fullFrame = viewport.dataset.fit !== 'contain';
  viewport.dataset.fit = fullFrame ? 'contain' : 'cover';
  $('frameFit').setAttribute('aria-pressed', String(fullFrame));
  draw();
};
$('graphCanvas').onclick = event => {
  const r = event.currentTarget.getBoundingClientRect();
  const hit = Object.entries(graphPoints).find(([,p])=>Math.hypot(p[0]-event.clientX+r.x,p[1]-event.clientY+r.y)<18);
  if (hit) chooseActor(hit[0]);
};
function showRecordedScene(mode) {
  sceneMode=mode;
  if(!$('network').hidden)setGraph(false);
  cancelInspection();mapView=false;
  $('viewMode').textContent=mode==='director'?'导演镜头':'实际仿真相机';
  $('overlay').hidden=false;$('worldMap').hidden=true;$('mapView').setAttribute('aria-pressed','false');
  const overview=$('overview');setImage('overview',window.atlasSceneBase?.()?.image||state?.images?.overview);if(overview.getAttribute('src'))overview.hidden=false;
  refresh();window.atlasRefresh();draw();
}
$('director').onclick=()=>showRecordedScene('director');
$('sceneMode').onclick=()=>showRecordedScene('scene');
$('fleetDockToggle').onclick=()=>{
  const hidden=$('fleetDock').toggleAttribute('hidden');
  $('fleetDockToggle').setAttribute('aria-expanded',String(!hidden));
};
$('runPause').onclick=()=>{$('play').click();window.atlasRefresh();};
$('opsReserve').onclick=()=>{$('missionDetails').open=true;};
$('presentation').onclick = () => {
  const enabled = document.body.classList.toggle('presentation-mode');
  $('presentation').textContent = enabled ? '退出投屏' : '投屏';
  $('presentation').setAttribute('aria-pressed',String(enabled));
  requestAnimationFrame(()=>{drawGraph();draw();});
};
window.addEventListener('resize', drawGraph);

const taskForm = $('taskForm');
const launchMission = taskForm.onsubmit;
const taskPreview = $('taskPreview');
let previewRequest = null;
taskForm.onsubmit = event => {
  event.preventDefault();
  if ($('start').disabled || replayAt !== null || archiveView) return;
  const mission = $('mission').value.trim(), scene = $('sceneSelect').value;
  if (!mission || !scene) { $('error').textContent='请选择场景并填写任务';return; }
  previewRequest={mission,scene};
  $('previewScene').textContent=$('sceneSelect').selectedOptions[0]?.textContent || scene;
  $('previewMission').textContent=mission;
  taskPreview.showModal();
};
$('confirmMission').onclick = () => {
  if (!taskPreview.open) return;
  if ($('start').disabled || replayAt !== null || archiveView || !previewRequest || previewRequest.mission !== $('mission').value.trim() || previewRequest.scene !== $('sceneSelect').value) {
    taskPreview.close();$('error').textContent='场景或任务状态已更新，请重新预览';return;
  }
  taskPreview.close();
  launchMission(new Event('submit',{cancelable:true}));
};
taskPreview.addEventListener('close',()=>{if(!taskPreview.open)previewRequest=null;});

document.addEventListener('keydown', event => {
  if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === 'k' && !taskPreview.open && !$('stopPreview').open) {
    event.preventDefault();openCommandPalette();return;
  }
  if (event.ctrlKey || event.metaKey || event.altKey || event.target.closest('input,select,textarea,button,[contenteditable]')) return;
  const button = {g:'graphToggle',d:'director',l:'live',f:'focusRobot'}[event.key.toLowerCase()];
  if (button && !$(button).hidden && !$(button).disabled) {event.preventDefault();$(button).click();}
  if (event.code==='Space' && replayAt!==null) {event.preventDefault();$('play').click();}
  if (event.key==='Escape' && document.body.classList.contains('presentation-mode')) $('presentation').click();
});

let commandActor = null, commandRun = null, commandBusy = false, commandAck = null;
const operatorStatus = {
  queued:'已下发，等待导航', moving:'正在前往', yielding:'等待路线安全通行',
  arrived:'已到达，原地待命', blocked:'行程中断，原地待命',
  paused:'已暂停', resumed:'已恢复自主巡检'
};

function openCommandPalette() {
  if($('commandPalette').open)return;
  commandActor=null;
  $('commandSearch').value='';
  showCommandResults();
  $('commandPalette').showModal();
}

function showCommandResults() {
  commandActor=null;
  $('actorCommand').hidden=true;
  $('commandSearch').hidden=false;
  $('commandResults').hidden=false;
  renderCommandResults();
  $('commandSearch').focus();
}

function showActorCommand(id) {
  chooseActor(id);
  commandActor=id;
  commandRun=state?.run_id;
  commandAck=null;
  $('commandActorName').textContent=id+' · '+actorLabel(id);
  $('commandError').textContent='';
  $('commandText').value='';
  $('commandText').placeholder=id.startsWith('U')?'例如 飞低一些、下降 2 米':'例如 暂停巡检、继续巡检';
  const kind=id.startsWith('U')?'aerial':'ground';
  const list=state?.scene?.cooperation?.exploration?.sectors||state?.frame?.search_mission?.sectors||[];
  const sectors=list.filter(s=>s.kind===kind&&!s.patrol_pair&&(!s.eligible_actors||s.eligible_actors.includes(id)));
  $('commandSector').replaceChildren(new Option('选择巡检分区',''),...sectors.map(s=>new Option(s.id,s.id)));
  $('commandVisitForm').hidden=maintenanceActor(id);
  $('commandTextForm').hidden=id==='M1';
  $('commandSearch').hidden=true;
  $('commandResults').hidden=true;
  $('actorCommand').hidden=false;
  updateActorCommand();
  $('commandBack').focus();
}

function updateActorCommand() {
  if (!commandActor) return;
  const actor=state?.actors?.[commandActor];
  const order=commandAck?.actor===commandActor&&
    (!actor?.operator_command||commandAck.issued_at>actor.operator_command.issued_at)
    ?commandAck:actor?.operator_command;
  const manual=order&&order.status!=='resumed';
  const live=state?.phase==='running'&&state.run_id===commandRun&&replayAt===null&&!archiveView;
  const reason=!live?'单机指令仅在实时巡检中可用。':
    actor?.operator_available?'':actor?.operator_unavailable_reason||
    (maintenanceActor(commandActor)&&!actor?'待命 · 尚未部署到场景。':'当前机器人暂不可下发单机指令。');
  $('commandAvailability').textContent=reason;
  $('commandLocate').disabled=!actor||$('focusRobot').disabled;
  const disabled=Boolean(reason)||commandBusy;
  $('commandPause').disabled=disabled||order?.status==='paused';
  $('commandResume').disabled=disabled||!manual;
  $('commandSector').disabled=disabled||$('commandSector').options.length<2;
  $('commandVisit').disabled=disabled||!$('commandSector').value;
  $('commandText').disabled=disabled;
  $('commandSendText').disabled=disabled||!$('commandText').value.trim();
  const height=order?.action==='altitude'&&order.target?' · 目标 Z '+order.target[2].toFixed(2)+' 米':'';
  const receipt=order?(operatorStatus[order.status]||order.status)+(order.sector?' · '+order.sector:'')+height:'';
  if ($('commandReceipt').textContent!==receipt) $('commandReceipt').textContent=receipt;
}

async function sendActorCommand(action) {
  if (!commandActor||commandBusy) return;
  const actor=commandActor,run_id=commandRun;
  const body={actor,run_id,action};
  if(action==='visit')body.sector=$('commandSector').value;
  if(action==='text')body.instruction=$('commandText').value.trim();
  $('commandError').textContent='';
  commandBusy=true;
  updateActorCommand();
  try {
    const receipt=await post('/api/command',body);
    if(commandActor===actor&&commandRun===run_id)commandAck=receipt;
    refresh();
  } catch(error) {
    if(commandActor===actor&&commandRun===run_id)$('commandError').textContent=error.message;
  } finally {
    commandBusy=false;
    updateActorCommand();
  }
}

function renderCommandResults() {
  const query=$('commandSearch').value.trim().toLowerCase();
  const ids=new Set([...Object.keys(state?.actors||{}),'H1','M1']);
  const list=[...ids].map(id=>[
    id+' · '+actorLabel(id)+(maintenanceActor(id)&&!state?.actors?.[id]?' · 待命':''),
    ()=>showActorCommand(id),true
  ]);
  const ally=query.match(/^(?:跟随|聚焦)\s*([ughml]\d+)$/i)?.[1]?.toUpperCase();
  if(ally&&state?.actors[ally]){
    list.unshift([($('focusRobot').disabled?'选择 ':'跟随 ')+ally,()=>{
      chooseActor(ally);
      if(!$('focusRobot').disabled){followedActor=ally;$('focusRobot').click();}
    }]);
  }
  list.push(['只看等待模型',()=>{$('fleetFilter').value='all';$('fleetSearch').value='等待模型';renderActors();}],
            ['显示全部设备',()=>{$('fleetSearch').value='';$('fleetFilter').value='all';renderActors();}],
            ['显示导航图',()=>{if(!mapView)$('mapView').click();}],
            ['返回导演镜头',()=>$('director').click()],
            ['返回全局场景',()=>showRecordedScene('scene')]);
  if(query)for(const sector of (state?.frame?.search_mission?.sectors||state?.scene?.cooperation?.exploration?.sectors||[])){
    if(!sector.id.toLowerCase().includes(query))continue;
    list.push(['分区 '+sector.id,()=>{
      const owner=state.frame?.search_mission?.visited?.[sector.id]?.actor;
      if(owner)chooseActor(owner);
      window.atlasSectorFocus=sector.position;
      if(!mapView)$('mapView').click();
      draw();
    }]);
  }
  const root=$('commandResults');
  const matched=list.filter(([name],index)=>(ally&&index===0)||name.toLowerCase().includes(query)).slice(0,16);
  root.replaceChildren(...matched.map(([label,action,keepOpen])=>{
    const button=document.createElement('button');button.type='button';button.textContent=label;
    button.onclick=()=>{if(!keepOpen)$('commandPalette').close();action();};return button;
  }));
  if(!matched.length)root.textContent='没有匹配的设备、分区或指令';
}
$('commandButton').onclick=openCommandPalette;
$('commandSearch').oninput=renderCommandResults;
$('commandSearch').onkeydown=event=>{if(event.key==='Enter'){event.preventDefault();$('commandResults').querySelector('button')?.click();}};
$('commandBack').onclick=showCommandResults;
$('commandLocate').onclick=()=>{$('commandPalette').close();$('focusRobot').click();};
$('commandOverview').onclick=()=>{$('commandPalette').close();showRecordedScene('scene');};
$('commandPause').onclick=()=>sendActorCommand('pause');
$('commandResume').onclick=()=>sendActorCommand('resume');
$('commandSector').onchange=updateActorCommand;
$('commandVisitForm').onsubmit=event=>{
  event.preventDefault();
  if(!$('commandVisit').disabled)sendActorCommand('visit');
};
$('commandText').oninput=updateActorCommand;
$('commandTextForm').onsubmit=event=>{
  event.preventDefault();
  if(!$('commandSendText').disabled)sendActorCommand('text');
};

$('stop').onclick=()=>{
  if(replayAt!==null||archiveView||$('stop').disabled)return;
  $('stopPhrase').value='';$('confirmStop').disabled=true;
  $('stopPreview').dataset.run=state?.run_id||'';
  $('stopPreview').showModal();
};
$('stopPhrase').oninput=()=>{$('confirmStop').disabled=$('stopPhrase').value.trim()!=='停止';};
$('confirmStop').onclick=async()=>{
  const dialog=$('stopPreview');
  if(!dialog.open||$('stopPhrase').value.trim()!=='停止'||dialog.dataset.run!==state?.run_id||$('stop').disabled)return;
  dialog.close();
  try{await post('/api/stop',{});await refresh();}catch(error){$('error').textContent=error.message;}
};
$('opsMore').addEventListener('click',event=>{if(event.target.closest('button,a'))$('opsMore').open=false;});
$('sceneSelect').addEventListener('change',()=>{syncLayers();draw();});

function formatTime(seconds) {
  const time=Math.max(0,Math.floor(seconds||0));
  return String(Math.floor(time/60)).padStart(2,'0')+':'+String(time%60).padStart(2,'0');
}

function updateAssignments() {
  if(!assignmentMode||!state)return;
  const root=$('fleetAssignments');
  const tasks=Object.entries(state.actors||{}).map(([id,actor])=>[id,actor.task?.instruction||actor.task?.mission||'等待分配']);
  const key=JSON.stringify([tasks,selected]);
  if(root.dataset.key===key)return;
  root.dataset.key=key;
  root.replaceChildren(...tasks.map(([id,text])=>{
    const item=document.createElement('button');item.type='button';
    item.textContent=id+' · '+text;item.setAttribute('aria-pressed',String(id===selected));
    item.onclick=()=>chooseActor(id);return item;
  }));
}
window.atlasFleetUpdated=(ids,filter)=>{
  for(const button of $('fleetFilters').querySelectorAll('button')){
    const kind=button.dataset.filter;
    const count=kind==='all'?ids.length:ids.filter(id=>id.startsWith(kind)).length;
    button.textContent=({all:'全部',U:'空中',G:'地面'})[kind]+' '+count;
    button.setAttribute('aria-pressed',String(kind===filter));
  }
};
function showAssignments(open){
  assignmentMode=open;
  $('assignmentTab').setAttribute('aria-pressed',String(open));
  $('fleetTab').setAttribute('aria-pressed',String(!open));
  $('robotList').hidden=open;$('fleetColumns').hidden=open;$('fleetAssignments').hidden=!open;
  updateAssignments();
}
$('fleetTab').onclick=()=>showAssignments(false);
$('assignmentTab').onclick=()=>showAssignments(true);
$('fleetPriority').onclick=()=>{
  const button=$('fleetPriority');
  button.setAttribute('aria-pressed',String(button.getAttribute('aria-pressed')!=='true'));renderActors();
};
$('fleetFilters').onclick=event=>{
  const button=event.target.closest('button');
  if(!button)return;
  $('fleetFilter').value=button.dataset.filter;$('fleetSearch').value='';showAssignments(false);renderActors();
};

$('mapRuler').replaceChildren(...Array.from('ABCDEFGHIJKLMNOPQRS',letter=>{
  const cell=document.createElement('span');cell.textContent=letter;return cell;
}));
window.atlasSceneBase=()=>sceneMode==='scene'&&!mapView&&!exploring&&overviewBase?.run===state?.run_id ? overviewBase : null;
function loadMapInset(frame){
  if(!state.run_id||insetRun===state.run_id||!frame)return;
  const run=state.run_id;insetRun=run;overviewBase=null;
  setImage('mapInsetImage',null);
  const query=new URLSearchParams({at:'0'});
  if(archiveView)query.set('recorded','1');
  fetch('/api/state?'+query).then(r=>r.ok?r.json():null).then(first=>{
    if(first?.run_id!==state.run_id||!first.images?.overview)return;
    setImage('mapInsetImage',first.images.overview);
    const camera=first.frame?.camera;
    if(!camera?.eye||!camera.target)return;
    overviewBase={run,image:first.images.overview,camera};
    if(window.atlasSceneBase())setImage('overview',overviewBase.image);
  }).catch(()=>{});
}

function surveyGrid() {
  const exploration=state.scene?.cooperation?.exploration;
  if(!exploration)return null;
  const sectors=(exploration.sectors||[]).filter(s=>s.kind==='aerial'&&s.id.startsWith('U-C'));
  const key=state.run_id+':'+sectors.length;
  if(sectorGrid?.key===key)return sectorGrid;
  const xs=[...new Set(sectors.map(s=>s.position[0]))].sort((a,b)=>a-b);
  const spacing=Math.min(...xs.slice(1).map((x,i)=>x-xs[i]).filter(x=>x>1));
  sectorGrid={key,sectors,spacing,bounds:exploration.mission_bounds};
  return sectorGrid;
}

window.atlasDrawSceneLayers=(context,project,[x,y,w,h],cameraMeta)=>{
  const grid=surveyGrid();
  const eye=cameraMeta?.eye,target=cameraMeta?.target;
  if(!grid?.bounds||!eye||!target||!Number.isFinite(grid.spacing)||
      eye[2]-target[2]<130||cameraMeta.director_pair||cameraMeta.director_focus==='maintenance'){
    $('mapScale').hidden=true;return;
  }
  const z=target[2],search=state.frame?.search_mission;
  const [x0,x1,y0,y1]=grid.bounds;
  const corners=(a,b,c,d)=>[[a,c,z],[b,c,z],[b,d,z],[a,d,z]].map(project);
  const polygon=(path)=>{
    if(path.some(p=>!p))return false;
    context.beginPath();context.moveTo(...path[0]);for(const point of path.slice(1))context.lineTo(...point);
    context.closePath();return true;
  };
  context.save();context.beginPath();context.rect(x,y,w,h);context.clip();
  if(atlasLayerEnabled('coverageLayer')){
    const half=grid.spacing/2;
    for(const sector of grid.sectors){
      const [sx,sy]=sector.position;
      if(!polygon(corners(sx-half,sx+half,sy-half,sy+half)))continue;
      if(!search?.visited?.[sector.id]){
        context.fillStyle='rgb(13 19 23 / .28)';context.fill();
      }else{
        context.strokeStyle='rgb(241 243 244 / .70)';context.lineWidth=1;context.stroke();
      }
    }
  }
  if(atlasLayerEnabled('gridLayer')){
    context.strokeStyle='rgb(230 235 240 / .16)';context.lineWidth=1;
    const line=(a,b)=>{const p=project(a),q=project(b);if(!p||!q)return;context.beginPath();context.moveTo(...p);context.lineTo(...q);context.stroke();};
    for(let i=x0;i<=x1;i+=grid.spacing)line([i,y0,z],[i,y1,z]);
    for(let j=y0;j<=y1;j+=grid.spacing)line([x0,j,z],[x1,j,z]);
  }
  if(atlasLayerEnabled('trailsLayer')){
    for(const [id,trail] of Object.entries(search?.trails||{})){
      const path=trail.map(([tx,ty])=>project([tx,ty,z])).filter(Boolean);
      if(path.length<2)continue;
      context.strokeStyle=id===selected?'#f1f2f3':'rgb(242 243 243 / .48)';
      context.lineWidth=id===selected?2:1;context.setLineDash([2,3]);
      context.beginPath();context.moveTo(...path[0]);for(const point of path.slice(1))context.lineTo(...point);context.stroke();
    }
    context.setLineDash([]);
  }
  context.restore();
  const a=project(target), scale=$('mapScale');
  scale.hidden=true;
  for(const units of [50,25,10]){
    const b=project([target[0]+units,target[1],z]);
    if(!a||!b)break;
    const width=Math.hypot(b[0]-a[0],b[1]-a[1]);
    if(width<12||width>76)continue;
    scale.hidden=false;
    scale.querySelector('span').style.width=width.toFixed(1)+'px';
    scale.querySelector('output').textContent=units+' 仿真单位';
    break;
  }
};

// A fast first state request can resolve before this deferred script loads.
window.atlasRefresh();
