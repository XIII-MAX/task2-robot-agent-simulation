(() => {
  const byId = id => document.getElementById(id);
  const dialog = byId('plyImport');
  const form = byId('plyImportForm');
  const name = byId('plyLabel');
  const file = byId('plyFile');
  const evidence = byId('plyScaleEvidence');
  const status = byId('plyImportStatus');
  const bar = byId('plyImportProgress');
  const error = byId('plyImportError');
  const submit = byId('submitPlyImport');
  const useScene = byId('useImportedScene');
  const active = new Set(['uploading', 'processing']);
  const stages = {
    checking_source: '校对源 PLY',
    prepare_scene: '准备场景数据',
    source_transcode: '转换 3D Gaussian 显示资产',
    index_full_scene: '分析场景范围和坐标',
    capture_full_scene: '采集重建视角',
    analyze_full_scene: '分析表面和尺度',
    build_full_scene: '生成地面、障碍碰撞层和导航图',
    refine_full_scene: '核对道路支撑和机器人净空',
    replace_global_ground_gaussians: '对齐显示地面和碰撞层',
    verify_ply_import_physics: '执行 PhysX 碰撞验收',
    register_scene: '登记已验收场景',
    registered: '已登记',
  };
  let current = {phase: 'idle'};
  let sending = false;
  let automaticName = '';
  let polling = false;

  function render(record) {
    current = record;
    const running = active.has(record.phase);
    for (const control of [name, file, evidence, submit]) control.disabled = running || sending;
    bar.hidden = !running && !sending;
    if (running && !sending) bar.removeAttribute('value');
    useScene.hidden = record.phase !== 'ready';
    if (record.phase === 'idle') status.textContent = '';
    if (record.phase === 'uploading') status.textContent = '正在接收 PLY 文件';
    if (record.phase === 'processing') status.textContent = record.label + ' · ' + (stages[record.stage] || '正在验收');
    if (record.phase === 'ready') status.textContent = record.label + ' 已通过验收，可在场景列表选择。';
    if (record.phase === 'failed') status.textContent = record.label + ' · 导入失败。' + (record.error || '');
  }

  async function poll() {
    if (polling || sending) return;
    polling = true;
    try {
      const response = await fetch('/api/ply-import', {cache: 'no-store'});
      if (!response.ok) throw Error('无法读取导入状态');
      if (!sending) render(await response.json());
    } catch {
      if (dialog.open) status.textContent = '暂时无法读取验收状态，正在重试。';
    } finally {
      polling = false;
    }
  }

  byId('openPlyImport').addEventListener('click', () => {
    error.textContent = '';
    dialog.showModal();
    poll();
  });
  byId('closePlyImport').addEventListener('click', () => dialog.close());
  file.addEventListener('change', () => {
    const chosen = file.files[0];
    if (chosen && (!name.value || name.value === automaticName)) {
      automaticName = chosen.name.replace(/\.ply$/i, '').slice(0, 80);
      name.value = automaticName;
    }
  });

  form.addEventListener('submit', async event => {
    event.preventDefault();
    if (sending || active.has(current.phase)) return;
    error.textContent = '';
    const ply = file.files[0];
    const label = name.value.trim();
    if (!ply || !/\.ply$/i.test(ply.name) || !label) {
      error.textContent = '请选择 PLY 文件并填写场景名称。';
      return;
    }
    if (ply.size > 4 * 1024 ** 3) {
      error.textContent = '单个 PLY 文件最大为 4 GiB。';
      return;
    }
    sending = true;
    render(current);
    let scaleHeader;
    const scale = evidence.files[0];
    if (scale) {
      try {
        if (scale.size > 12 * 1024) throw Error();
        const bytes = new Uint8Array(await scale.arrayBuffer());
        const parsed = JSON.parse(new TextDecoder().decode(bytes));
        if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) throw Error();
        scaleHeader = btoa(String.fromCharCode(...bytes));
      } catch {
        sending = false;
        render(current);
        error.textContent = '请选择 12 KiB 以内的尺度证据 JSON 文件。';
        return;
      }
    }
    status.textContent = '正在上传 PLY';
    bar.value = 0;
    const xhr = new XMLHttpRequest();
    xhr.open('POST', '/api/ply-import?' + new URLSearchParams({label}));
    xhr.responseType = 'json';
    xhr.setRequestHeader('Content-Type', 'application/octet-stream');
    if (scaleHeader) xhr.setRequestHeader('X-PLY-Scale-Evidence', scaleHeader);
    xhr.upload.onprogress = event => {
      if (!event.lengthComputable) return;
      const percentage = Math.round(event.loaded / event.total * 100);
      bar.value = percentage;
      status.textContent = '正在上传 PLY · ' + percentage + '%';
    };
    xhr.onload = () => {
      sending = false;
      if (xhr.status === 202) {
        render(xhr.response);
        form.reset();
        automaticName = '';
      } else {
        render(current);
        error.textContent = xhr.response?.error || '上传失败，请重新提交。';
      }
      poll();
    };
    xhr.onerror = () => {
      sending = false;
      render(current);
      error.textContent = '上传连接中断，请重新提交。';
      poll();
    };
    xhr.send(ply);
  });

  useScene.addEventListener('click', async () => {
    if (typeof refresh === 'function') await refresh();
    const picker = byId('sceneSelect');
    if (picker.disabled) {
      error.textContent = '当前任务结束后即可切换场景。';
      return;
    }
    if (![...picker.options].some(option => option.value === current.scene_id && !option.disabled)) {
      error.textContent = '场景列表正在更新，请稍后再选用。';
      return;
    }
    picker.value = current.scene_id;
    picker.dispatchEvent(new Event('change'));
    dialog.close();
    picker.focus();
  });
  setInterval(() => {
    if (dialog.open || active.has(current.phase)) poll();
  }, 2200);
})();
