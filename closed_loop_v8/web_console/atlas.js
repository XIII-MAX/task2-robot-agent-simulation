'use strict';

const tracks = {task:'任务', message:'通信', alert:'告警', action:'动作'};
const trackColors = {task:'#75debf', message:'#7dd3fc', alert:'#f0b66a', action:'#aeb8f6'};
const atlasLabels = {
  searching:'分区搜索', locking:'发现与锁定', bidding:'邻域报价', forming:'跨区集合',
  holding:'联合围控', paused:'观测中断 · 联合暂停', reforming:'重新协商 · 更换跟踪者', completed:'联合任务完成',
};
let timelineKey = '';
let graphPoints = {};
let graphRosterKey = '';

function seekAtlas(time, play = false) {
  if (!state?.frame && !archiveView) return;
  exploring = false;
  inspection = null;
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
  const replaying = archiveView || replayAt !== null || state.replay;
  const button = $('archive');
  button.disabled = !replaying && !state.accepted_recording;
  button.textContent = replaying ? '返回实时控制台' : '查看已验收实录';
  button.classList.toggle('primary', replaying);
}

function focusDossier(tab) {
  const evidence = tab === 'trace';
  $('dossierTrace').setAttribute('aria-pressed', String(evidence));
  $('dossierSense').setAttribute('aria-pressed', String(!evidence));
  $('dossierEvidence').hidden = !evidence;
  $('dossierSensors').hidden = evidence;
  renderDossier();
  if (!evidence) requestSensor();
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
  if (message.id?.startsWith('maintenance:')) return '#ffc47c';
  if (/^(ABORT|FAULT|STOP)/.test(message.text)) return '#f0b66a';
  return message.source?.startsWith('U') ? '#7dd3fc' : '#75debf';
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
  if ($('linksToggle').getAttribute('aria-pressed') !== 'true') return;
  const links = visibleMessages(5).slice(-7);
  const time = state.frame.sim_time;
  const target = state.frame.cooperation_mission?.target?.position;
  const point = actor => {
    const p = agents?.[actor]?.position;
    if (!p) return null;
    return project(target && actor.startsWith('U') ? [p[0], p[1], target[2]] : p);
  };
  context.save();
  context.beginPath();context.rect(x,y,w,h);context.clip();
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

function drawGraph() {
  const canvas = $('graphCanvas');
  if ($('network').hidden || !visibleCanvas(canvas)) return;
  const w = canvas.clientWidth, h = canvas.clientHeight, context = canvasContext(canvas,w,h);
  const live = Object.keys(state?.actors || {});
  const deployment = state?.frame?.cooperation_mission?.maintenance;
  const pairs = state?.scene?.cooperation?.exploration?.patrol_pairs ?? [];
  const waiting = ['dispatching','deploying'].includes(deployment?.phase);
  const ids = [...new Set([...live, ...(waiting ? Object.keys(deployment.deployment_anchors ?? {}) : [])])].sort();
  const key = ids.join(',') + ':' + live.length + ':' + selected;
  if (graphRosterKey !== key) {
    graphRosterKey = key;
    $('graphRoster').replaceChildren(...ids.map(actor => {
      const button = document.createElement('button');
      button.type = 'button';button.textContent = actor;
      button.disabled = !state.actors[actor];
      button.setAttribute('aria-pressed', String(actor === selected));
      button.onclick = () => chooseActor(actor);
      return button;
    }));
  }
  if (!ids.length) { graphPoints = {};return; }
  if (pairs.length && h>=225) {
    const reinforcements = ids.filter(id=>id==='H1'||id==='M1');
    const gap = (h-(reinforcements.length ? 104 : 59))/Math.max(1,pairs.length-1);
    graphPoints = {};
    pairs.forEach((pair,index) => {
      const y=26+gap*index;
      if (ids.includes(pair.air)) graphPoints[pair.air]=[w*.23,y];
      if (ids.includes(pair.ground)) graphPoints[pair.ground]=[w*.77,y];
    });
    reinforcements.forEach((id,index)=>{graphPoints[id]=[w*(index ? .77 : .23),h-30];});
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
    const handoff = message.id?.startsWith('maintenance:');
    context.globalAlpha = involvesSelection(message) ? .95 : .38;
    const tint=handoff ? '#f2ac64' : message.source.startsWith('U') ? '#94c8ff' : '#8fdacc';
    drawArc(context,graphPoints[message.source],graphPoints[message.destination],tint,.09);
  }
  context.globalAlpha = 1;
  for (const [id,[x,y]] of Object.entries(graphPoints)) {
    const air = id.startsWith('U'), r=id===selected ? 12 : 9;
    context.fillStyle = id === selected ? '#325767' : '#18242d';
    const reinforcement = id==='H1'||id==='M1';
    context.strokeStyle = reinforcement ? '#f2ac64' : air ? '#94c8ff' : '#8fdacc';
    context.lineWidth = id === selected ? 2.7 : 1.5;
    context.setLineDash(live.includes(id) ? [] : [3,3]);
    context.beginPath();
    if (air) { context.moveTo(x,y-r);context.lineTo(x+r,y);context.lineTo(x,y+r);context.lineTo(x-r,y);context.closePath(); }
    else context.rect(x-r,y-r,2*r,2*r);
    context.fill();context.stroke();
    context.setLineDash([]);
    context.fillStyle='#edf4fa';context.font='600 12px monospace';context.textAlign='center';context.fillText(id,x,y+r+14);
  }
}

async function loadTimeline() {
  const key = `${state?.run_id}:${state?.phase}:${archiveView}`;
  if (key === timelineKey) return;
  timelineKey = key;
  const expectedRun = state?.run_id;
  const root = $('timeTracks');
  root.replaceChildren();
  const lanes = {};
  for (const [id,label] of Object.entries(tracks)) {
    const row = document.createElement('div');row.className='track-row';
    const caption = document.createElement('span');caption.textContent=label;
    const rail = document.createElement('div');rail.className='track-rail';
    rail.style.setProperty('--track-color',trackColors[id]);lanes[id]=rail;
    row.append(caption,rail);root.append(row);
  }
  $('timelineNote').textContent = '可拖动上方游标定位实录';
  if (!expectedRun || state.phase !== 'completed') return;
  try {
    const response = await fetch('/api/timeline'+(archiveView?'?recorded=1':''));
    if (!response.ok) throw new Error('timeline');
    const data = await response.json();
    if (timelineKey!==key || data.run_id!==expectedRun) return;
    for (const marker of data.markers) {
      const rail = lanes[marker.lane];if (!rail) continue;
      const button = document.createElement('button');button.type='button';button.className='track-marker';
      button.style.left=`${Math.min(99.5,100*marker.time/Math.max(1,state.duration))}%`;
      button.title = `${marker.time.toFixed(1)} s · ${marker.label}${marker.actor ? ' · '+marker.actor : ''}`;
      button.setAttribute('aria-label',button.title);
      button.onclick = () => {
        seekAtlas(Math.min(state.duration,marker.time+.7));
        if (state.actors[marker.actor]) chooseActor(marker.actor);
      };
      rail.append(button);
    }
    $('timelineNote').textContent = `${data.markers.length} 个实录事件标记 · 点击定位`;
  } catch {
    if (timelineKey===key) $('timelineNote').textContent='事件索引暂不可用，可使用回放游标';
  }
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
  if (document.body.dataset.phase !== state.phase) document.body.dataset.phase = state.phase;
  updateArchiveButton();
  $('atlasMode').textContent = state.replay || archiveView ? 'SIM / 实录回放' : state.phase==='running' ? 'SIM / 在线任务' : state.phase==='completed' ? 'SIM / 已完成' : 'SIM / 待命';
  $('playRate').hidden = replayAt === null;
  $('live').textContent = archiveView ? '返回控制台' : '返回最新';
  const frame = state.frame;
  renderMissionStages(frame);
  const search = frame?.search_mission;
  const phase = frame?.cooperation_mission?.phase;
  $('stagePulse').hidden = !frame;
  $('pulsePhase').textContent = atlasLabels[phase] || phases[state.phase] || '场景态势';
  $('pulseCoverage').textContent = search?.total ? `${search.visited_count} / ${search.total}` : '';
  $('pulseFleet').textContent = search?.total ? `分区已访问 · ${Object.keys(state.actors).length} 台` : `${Object.keys(state.actors).length} 台 · 实际仿真`;
  const direction = !exploring && !mapView;
  $('director').setAttribute('aria-pressed', String(direction));
  const caption = $('directorCaption');
  caption.hidden = !direction || !frame || !atlasLabels[phase];
  const focus = frame?.camera?.director_focus;
  const pair = frame?.camera?.director_pair;
  caption.textContent = focus==='maintenance' ? (frame?.cooperation_mission?.vision?'A1 处置现场 · H1 与 Franka':'T1 处置现场 · H1 与 Franka') :
      pair ? `${pair.id} 空地巡检 · ${pair.air} / ${pair.ground} · ◇ 无人机地面投影` :
      `${atlasLabels[phase] || ''}${focus && focus!=='joint_team' ? ' · '+focus+' 所在分区' : ''}`;
  for (const rail of $('timeTracks').querySelectorAll('.track-rail')) rail.style.setProperty('--cursor',`${100*(frame?.sim_time||0)/Math.max(1,state.duration||0)}%`);
  renderDossier();drawGraph();renderCameraWall();renderTaskBoard();loadTimeline();
};

$('archive').onclick = () => {
  if (archiveView || replayAt !== null || state?.replay) $('live').click();
  else openArchive();
};
$('fleetSearch').oninput = renderActors;
$('dossierSense').onclick = () => focusDossier('sense');
$('dossierTrace').onclick = () => focusDossier('trace');
$('taskTab').onclick = () => focusDossier('trace');
$('sensorTab').onclick = () => focusDossier('sense');
$('cameraWall').ontoggle = renderCameraWall;
$('taskBoard').ontoggle = renderTaskBoard;
$('graphToggle').onclick = () => {
  const panel = $('network');panel.hidden = !panel.hidden;
  $('graphToggle').setAttribute('aria-pressed',String(!panel.hidden));
  document.querySelector('.stage-content').classList.toggle('split',!panel.hidden);
  requestAnimationFrame(()=>{drawGraph();draw();});
};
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
$('linksToggle').onclick = () => {
  const button=$('linksToggle');button.setAttribute('aria-pressed',String(button.getAttribute('aria-pressed')!=='true'));draw();
};
$('director').onclick = () => {
  exploring=false;inspection=null;mapView=false;
  $('overlay').hidden=false;$('worldMap').hidden=true;$('mapView').setAttribute('aria-pressed','false');
  const overview=$('overview');setImage('overview',state?.images?.overview);if(overview.getAttribute('src'))overview.hidden=false;
  refresh();window.atlasRefresh();draw();
};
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
  if (event.ctrlKey && event.key.toLowerCase() === 'k' && !taskPreview.open) {
    event.preventDefault();if(document.body.classList.contains('presentation-mode'))$('presentation').click();$('fleetSearch').focus();return;
  }
  if (event.ctrlKey || event.metaKey || event.altKey || event.target.closest('input,select,textarea,button,[contenteditable]')) return;
  const button = {g:'graphToggle',d:'director',l:'live',f:'focusRobot'}[event.key.toLowerCase()];
  if (button && !$(button).hidden && !$(button).disabled) {event.preventDefault();$(button).click();}
  if (event.code==='Space' && replayAt!==null) {event.preventDefault();$('play').click();}
  if (event.key==='Escape' && document.body.classList.contains('presentation-mode')) $('presentation').click();
});

// A fast first state request can resolve before this deferred script loads.
window.atlasRefresh();
