const find = id => document.getElementById(id);
const statusLabels = {
  idle: '待启动', starting: '启动 Isaac Sim', initializing: '初始化物理场景',
  patrol_pending: '等待 H1 巡检授权', approach: 'H1 巡检接近', obstruction_report: 'H1 报告堵塞',
  clearance_pending: 'Franka 接收清障请求', relocating: 'Franka 抓移中',
  release_report: 'Franka 回报移出', passage_pending: 'H1 测距复核',
  traversing: 'H1 步行验证', passage_report: 'H1 回报通过',
  complete: '通行已验证', failed: '仿真未完成', stopped: '已停止',
  aerial_search: '无人机分区搜索', target_locked: 'U1 已锁定移动载荷',
  ground_approach: '头车接近观察位', road_blocked: 'G1 遇阻等待',
  human_yielding: 'H1 通行后让出车道', human_clear: 'H1 已到安全区，U1 续报锁定',
  ground_release: '收到通行确认，三车获准行动',
  forming: '三车独立驶向围控位', holding: '空地联合围控',
};
const stageByPhase = {
  patrol_pending: 0, approach: 0, obstruction_report: 1, clearance_pending: 1, relocating: 2,
  release_report: 2, passage_pending: 3, traversing: 3, passage_report: 3, complete: 4
};
const hStatus = ['巡检接近', '报告阻塞并等待', '等待机械臂回报', '测距并步行复核', '已通过原阻塞点'];
const mStatus = ['待命', '接收清障请求', '夹取并移出障碍', '已释放障碍，保持撤离', '清障完成'];
const actorActions = {
  hold_for_clearance_request: '等待头车的实测堵塞报告', begin_patrol: '沿等待线接近',
  report_obstruction: '已复核堵塞，等待机械臂', verify_lane: '复扫并步行通过',
  report_passage: '已通过原阻塞点', clear_vehicle_lane: '移向车道外安全区',
  confirm_vehicle_lane_clear: '已到安全区并发出放行确认',
  remove_obstruction: '夹取并移走障碍', report_release: '已释放障碍并让出车道',
};
const joints = {
  aerial_search: 0, target_locked: 0, ground_approach: 1, road_blocked: 1,
  patrol_pending: 2, approach: 2, obstruction_report: 2, clearance_pending: 2, relocating: 2,
  release_report: 3, passage_pending: 3, traversing: 3, passage_report: 3, human_yielding: 3, human_clear: 3,
  ground_release: 4, forming: 4, holding: 4, complete: 5,
};
let current;
let replay;
let replayPosition = null;
let timer = null;
let busy = false;
let messageKey = '';
const api = '/api/maintenance/';

async function request(path, method = 'GET', body) {
  const options = {method, cache: 'no-store'};
  if (body) {
    options.headers = {'Content-Type': 'application/json'};
    options.body = JSON.stringify(body);
  }
  const response = await fetch(api + path, options);
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || '请求失败');
  return result;
}

function showError(message) {
  find('error').hidden = !message;
  find('error').textContent = message || '';
}

function renderMessages(messages) {
  const key = JSON.stringify(messages);
  if (key === messageKey) return;
  messageKey = key;
  const rows = [...messages].reverse().map(event => {
    const row = document.createElement('li');
    const peer = document.createElement('b');
    peer.textContent = event.sender + ' → ' + event.recipient + ' · ' + (event.tick / 200).toFixed(1) + ' s';
    const text = document.createElement('span');
    text.textContent = event.message;
    const receipt = document.createElement('small');
    receipt.textContent = [event.receipt?.provider, event.receipt?.model, event.receipt?.response_id]
      .filter(Boolean).join(' · ');
    row.append(peer, text, receipt);
    return row;
  });
  find('messages').replaceChildren(...rows);
  find('noMessages').hidden = !!rows.length;
  find('receipts').textContent = messages.filter(event => event.receipt?.mode === 'live').length + ' 条回执';
}

function render(state, messages = []) {
  const {phase, image, sim_time: seconds = 0, measurements = {}} = state;
  const stage = stageByPhase[phase] ?? -1;
  const joint = current?.task === 'joint' || current?.scene?.mission === 'joint_factory'
    || (!current?.run_id && find('task').value === 'joint');
  const formation = measurements.joint || {};
  const stageNumber = joint ? joints[phase] ?? -1 : stage;
  const stages = find('stages');
  if (stages.dataset.joint !== String(joint)) {
    const labels = joint ? ['空中锁定', '头车遇阻', '人形与机械臂清障', '复核放行', '三车围控']
      : ['巡检探测', '报告堵塞', '抓移障碍', '行走复核'];
    stages.replaceChildren(...labels.map(label => {
      const item = document.createElement('li');
      item.textContent = label;
      return item;
    }));
    stages.dataset.joint = String(joint);
  }
  find('missionTitle').textContent = joint ? '厂区联合任务' : '通道清障';
  find('missionDescription').textContent = joint
    ? '空中持续追踪，地面车等候复核放行后联合围控。'
    : 'Unitree H1 检出并复核，Franka Panda 夹取并移走障碍。';
  find('aerialRobot').hidden = find('groundRobot').hidden = find('supportRoster').hidden = !joint;
  find('airStatus').textContent = formation.tracked
    ? '连续原生观测 · ' + formation.tracker_samples + ' 次' : '搜索移动载荷';
  find('groundStatus').textContent = formation.enclosed ? '三车已形成围控' : formation.gate_released
    ? '已获通行确认 · 三车分别就位' : '阻塞区保持关闭';
  find('phase').textContent = phase === 'complete' && joint ? '联合围控已验证'
    : statusLabels[phase] || '仿真运行中';
  find('clock').textContent = seconds.toFixed(1) + ' s';
  for (const [index, step] of [...stages.children].entries()) {
    step.classList.toggle('done', index < stageNumber);
    if (index === stageNumber) step.setAttribute('aria-current', 'step');
    else step.removeAttribute('aria-current');
  }
  find('hStatus').textContent = (joint ? actorActions[formation.actors?.H1] : hStatus[stage])
    || '巡检与通行复核';
  find('mStatus').textContent = (joint ? actorActions[formation.actors?.M1] : mStatus[stage])
    || '夹取与障碍移出';
  find('metricOne').textContent = joint ? '清障通行闸门' : 'H1 前进距离';
  find('distance').textContent = joint ? (formation.gate_released ? '已放行' : '关闭')
    : (measurements.h1_position_m
      ? Math.max(0, measurements.h1_position_m[0] + 1.65).toFixed(2) + ' m' : '—');
  find('lift').textContent = Number.isFinite(measurements.obstruction_peak_m)
    ? Math.max(0, measurements.obstruction_peak_m - .02575).toFixed(2) + ' m' : '—';
  find('metricThree').textContent = joint ? '三车围控保持' : '通行验证';
  find('verified').textContent = joint ? (formation.hold_s ?? 0).toFixed(1) + ' / 10 s'
    : (phase === 'complete' ? '通过' : '待复核');
  if (!image) {
    find('scene').hidden = true;
    find('empty').hidden = false;
  } else {
    const source = api + 'image?' + new URLSearchParams({run: current.run_id, name: image});
    if (find('scene').getAttribute('src') !== source) find('scene').src = source;
    find('scene').hidden = false;
    find('empty').hidden = true;
  }
  const view = joint && state.cameras?.U1;
  find('trackerView').hidden = !view;
  if (view) {
    const source = api + 'image?' + new URLSearchParams({run: current.run_id, name: view});
    if (find('trackerImage').getAttribute('src') !== source) find('trackerImage').src = source;
  }
  renderMessages(messages);
}

function stopPlaying() {
  clearInterval(timer);
  timer = null;
  find('play').textContent = '播放实录';
}

function seek(index) {
  const frame = replay?.frames[index];
  if (!frame) return;
  replayPosition = index;
  find('seek').value = index;
  const elapsed = frame.sim_time.toFixed(1) + ' s';
  find('replayTime').textContent = elapsed;
  render(frame, replay.messages.filter(event => event.tick <= frame.frame));
}

async function refresh() {
  try {
    const state = await request('state');
    if (state.run_id !== current?.run_id) {
      showError('');
      stopPlaying();
      replayPosition = null;
      replay = null;
      find('player').hidden = true;
    }
    current = state;
    find('sceneName').textContent = state.scene?.label || '现场总览';
    find('task').disabled = find('start').disabled = busy || current.running;
    find('stop').disabled = busy || !current.running;
    if (replayPosition === null) render(current, current.messages);
    if (current.summary?.error) showError(current.summary.error);
    if (current.phase === 'complete' && !replay) {
      const run = current.run_id;
      const result = await request('replay?' + new URLSearchParams({run}));
      if (run !== current.run_id) return;
      replay = result;
      if (replay.frames.length) {
        find('seek').max = replay.frames.length - 1;
        find('seek').value = find('seek').max;
        find('player').hidden = false;
      }
    }
  } catch (error) {
    showError(error.message);
  }
}

async function command(action) {
  busy = true;
  find('start').disabled = find('stop').disabled = true;
  showError('');
  try {
    await request(action, 'POST', action === 'start' ? {task: find('task').value} : undefined);
  } catch (error) {
    showError(error.message);
  } finally {
    busy = false;
    await refresh();
  }
}

find('start').addEventListener('click', () => command('start'));
find('stop').addEventListener('click', () => command('stop'));
find('seek').addEventListener('input', event => {
  stopPlaying();
  seek(Number(event.target.value));
});
find('latest').addEventListener('click', () => {
  stopPlaying();
  replayPosition = null;
  find('replayTime').textContent = '';
  find('seek').value = find('seek').max;
  render(current, current.messages);
});
find('play').addEventListener('click', () => {
  if (timer) {
    stopPlaying();
    return;
  }
  if (!replay?.frames.length) return;
  if (replayPosition === null || replayPosition === replay.frames.length - 1) seek(0);
  find('play').textContent = '暂停';
  timer = setInterval(() => {
    if (replayPosition + 1 >= replay.frames.length) stopPlaying();
    else seek(replayPosition + 1);
  }, 200);
});

async function poll() {
  await refresh();
  setTimeout(poll, document.hidden ? 3000 : current?.running ? 300 : 1250);
}
poll();
