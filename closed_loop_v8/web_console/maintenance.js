const find = id => document.getElementById(id);
const steps = [...document.querySelectorAll('.stages li')];
const statusLabels = {
  idle: '待启动', starting: '启动 Isaac Sim', initializing: '初始化物理场景',
  patrol_pending: '等待 H1 巡检授权', approach: 'H1 巡检接近', obstruction_report: 'H1 报告堵塞',
  clearance_pending: 'Franka 接收清障请求', relocating: 'Franka 抓移中',
  release_report: 'Franka 回报移出', passage_pending: 'H1 测距复核',
  traversing: 'H1 步行验证', passage_report: 'H1 回报通过',
  complete: '通行已验证', failed: '仿真未完成', stopped: '已停止'
};
const stageByPhase = {
  patrol_pending: 0, approach: 0, obstruction_report: 1, clearance_pending: 1, relocating: 2,
  release_report: 2, passage_pending: 3, traversing: 3, passage_report: 3, complete: 4
};
const hStatus = ['巡检接近', '报告阻塞并等待', '等待机械臂回报', '测距并步行复核', '已通过原阻塞点'];
const mStatus = ['待命', '接收清障请求', '夹取并移出障碍', '已释放障碍，保持撤离', '清障完成'];
let current;
let replay;
let replayPosition = null;
let timer = null;
let busy = false;
let messageKey = '';
const api = '/api/maintenance/';

async function request(path, method = 'GET') {
  const response = await fetch(api + path, {method, cache: 'no-store'});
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
  find('phase').textContent = statusLabels[phase] || '仿真运行中';
  find('clock').textContent = seconds.toFixed(1) + ' s';
  for (const [index, step] of steps.entries()) {
    step.classList.toggle('done', index < stage);
    if (index === stage) step.setAttribute('aria-current', 'step');
    else step.removeAttribute('aria-current');
  }
  find('hStatus').textContent = hStatus[stage] || '巡检与通行复核';
  find('mStatus').textContent = mStatus[stage] || '夹取与障碍移出';
  find('distance').textContent = measurements.h1_position_m
    ? Math.max(0, measurements.h1_position_m[0] + 1.65).toFixed(2) + ' m' : '—';
  find('lift').textContent = Number.isFinite(measurements.obstruction_peak_m)
    ? Math.max(0, measurements.obstruction_peak_m - .02575).toFixed(2) + ' m' : '—';
  find('verified').textContent = phase === 'complete' ? '通过' : '待复核';
  if (!image) {
    find('scene').hidden = true;
    find('empty').hidden = false;
  } else {
    const source = api + 'image?' + new URLSearchParams({run: current.run_id, name: image});
    if (find('scene').getAttribute('src') !== source) find('scene').src = source;
    find('scene').hidden = false;
    find('empty').hidden = true;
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
    find('start').disabled = busy || current.running;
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
    await request(action, 'POST');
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
