const prefix = '/fruit-capture/';
const element = name => document.getElementById('capture-' + name);
const props = {apple: '苹果', banana: '香蕉', grapes: '葡萄', hamburger: '汉堡', orange: '橙子'};
const outcomes = {success: '成功', failure: '失败', invalid: '无效'};
const buttons = ['start', 'success', 'failure', 'cancel'];
const state = element('state');
const directory = element('directory');
const task = element('task');
const layout = element('layout');
layout.onchange = () => { closeReplay(); void loadDirectory(); };
const hints = {
  basket_place: '每轮放一个道具，抓起后放进同一个篮子。',
  sort_items: '每轮放一个道具，抓起后放进对应的料盒。',
  pour_water: '双臂配合倒水，放回源杯，将接水杯平稳递到前方。'
};

function updateTask() {
  const pour = task.value === 'pour_water';
  element('fruit-label').hidden = pour;
  element('fruit').hidden = pour;
  element('hint').textContent = hints[task.value] + (pour ? ' 建议 45～90 秒，超时可继续录制。' : ' 建议 20～30 秒，超时可继续录制。');
  if (directory.open) void loadDirectory();
}

task.onchange = () => {
  notice = '';
  closeReplay();
  updateTask();
  render();
};
let status, busy = false, polling = false, revision = 0, notice = '';
let qualityId;
let lastEpisodeId, directoryRevision = 0;
const stages = ['抓杯', '倒水', '放回', '递杯'];
element('stage').onclick = () => {
  const active = status?.active;
  if (active) update('stage', {id: active.id, stage: stages[Object.keys(active.stages || {}).length]});
};
let replayEpisode, replayLoad, frames = [], firstTimestamp, playback, frameRevision = 0, imageUrls = [];
const views = [
  {camera: 'overhead', name: 'overhead', label: '俯视'},
  {camera: 'wrist_left', name: 'left', label: '左腕'},
  {camera: 'wrist_right', name: 'wrist', label: '右腕'}
];

function render() {
  const active = status?.active;
  const data = document.body.dataset;
  if (busy) data.saving = '1';
  else delete data.saving;
  if (active) {
    data.recording = '1';
    if (data.workspace === 'auto') window.dispatchEvent(new Event('workbench-occupied'));
  } else if (status) delete data.recording;
  const last = status?.last;
  const waiting = !!active && active.samples === 0;
  for (const name of buttons) {
    const button = element(name);
    button.hidden = name === 'start' ? !!active : !active;
    button.disabled = busy || !status || (name === 'start' && !status.ready) ||
      (waiting && (name === 'success' || name === 'failure'));
  }
  task.disabled = !!active || busy;
  if (active && task.value !== (active.task || 'basket_place')) {
    task.value = active.task || 'basket_place';
    updateTask();
  }
  element('fruit').disabled = !!active || busy;
  if (active?.fruit) element('fruit').value = active.fruit;
  const waitingFor = status?.missing.length ? status.missing.join('、') : '首个完整样本';
  const message = notice || (waiting ? '录制已开启，等待 ' + waitingFor :
    active ? '正在录制' : status?.ready ? '可以开始录制' : status ?
    '等待 ' + waitingFor : '采集服务未连接');
  if (state.textContent !== message) state.textContent = message;
  state.dataset.recording = String(!!active);
  const count = element('count');
  count.hidden = !active;
  const stage = stages[Object.keys(active?.stages || {}).length];
  element('stage').hidden = !active?.samples || active.task !== 'pour_water' || !stage;
  element('stage').disabled = busy;
  if (stage) element('stage').textContent = '标记阶段 · ' + stage;
  if (active) count.textContent = `${episodeLabel(active)} · ${(active.duration_s || 0).toFixed(1)} 秒 · ${active.samples} 个样本`;
  element('last').hidden = !last;
  element('undo').hidden = !!active || !last?.saved;
  element('undo').disabled = busy || !!active || !last?.saved;
  if (last) {
    element('result').textContent = '最近一轮 ' + describeEpisode(last) +
      (last.reason ? ' · ' + last.reason : ' · 已保存');
  }
  element('replay').hidden = !last?.saved || !last.samples;
  if (status && last?.id !== lastEpisodeId) {
    if (replayEpisode && replayEpisode.id === lastEpisodeId) closeReplay();
    lastEpisodeId = last?.id;
    if (directory.open) void loadDirectory();
  }
  element('quality').hidden = !last?.saved;
  if (last?.saved && last.id !== qualityId) void loadQuality(last.id);
  else if (status && !last?.saved) qualityId = undefined;
}

function episodeLabel(episode) {
  const label = Array.from(task.options).find(option => option.value === (episode.task || 'basket_place'))?.textContent || '示教';
  return [label, episode.dual ? '双臂' : '右臂', props[episode.fruit] || episode.fruit].filter(Boolean).join(' · ');
}

function describeEpisode(episode) {
  return `${episodeLabel(episode)} · ${outcomes[episode.outcome] || '已保存'} · ${episode.samples || 0} 个样本${Number.isFinite(episode.duration_s) ? " · " + episode.duration_s.toFixed(1) + " 秒" : ""}`;
}

function showBatches(episodes) {
  const batches = new Map();
  for (const episode of episodes) {
    const id = episode.official_batch;
    if (!/^[0-9a-f]{32}$/.test(id)) continue;
    if (!batches.has(id)) batches.set(id, { total: 0, successes: 0 });
    const batch = batches.get(id);
    batch.total++;
    if (episode.outcome === 'success') batch.successes++;
  }
  for (const [id, batch] of batches) {
    const link = document.createElement('a');
    link.href = prefix + 'batches/' + task.value + '/' + id + '.zip';
    link.download = task.value + '-' + id + '.zip';
    link.textContent = '导出 ' + task.selectedOptions[0].textContent + ' · ' + id.slice(0, 8);
    const count = document.createElement('span');
    count.textContent = `共 ${batch.total} 轮，成功 ${batch.successes} 轮`;
    link.append(count);
    element('batches').append(link);
  }
}

async function request(path, options) {
  const response = await fetch(prefix + path, options);
  if (!response.ok) {
    const body = await response.json().catch(() => ({}));
    throw new Error(body.error || '采集服务请求失败');
  }
  return response;
}

function showStats(episodes, report) {
  const groups = task.value === 'pour_water' ? [null] : ['banana', 'grapes', 'hamburger'];
  for (const episode of episodes) if (!groups.includes(episode.fruit)) groups.push(episode.fruit);
  element('stats').replaceChildren(...groups.map(prop => {
    const rows = episodes.filter(item => item.fruit === prop);
    const passed = rows.filter(item => report?.results[item.id]?.status === 'pass').length;
    const success = rows.filter(item => item.outcome === 'success').length;
    const ratio = rows.length ? Math.round(success * 100 / rows.length) + '%' : '—';
    const cell = document.createElement('div');
    const heading = document.createElement('strong');
    heading.textContent = props[prop] || prop || '倒水递杯';
    cell.append(heading, '成功 ' + success + '/' + rows.length + ' · ' + ratio + (report ? ' · 合格 ' + passed : ''));
    return cell;
  }));
}

async function loadDirectory() {
  const summary = element('directory-status');
  const list = element('directory-episodes');
  const requestId = ++directoryRevision;
  element('stats').replaceChildren();
  element('audit').disabled = true;
  element('merged').hidden = true;
  element('audit-result').textContent = '';
  element('directory-paths').hidden = true;
  element('batches').replaceChildren();
  list.replaceChildren();
  summary.textContent = '正在读取采集目录…';
  try {
    const data = await (await request('directory?task=' + task.value)).json();
    if (requestId !== directoryRevision || !directory.open) return;
    const arms = layout.value;
    data.episodes = data.episodes.filter(row => Boolean(row.dual) === (arms === 'dual'));
    showBatches(data.episodes);
    showStats(data.episodes);
    const audit = element('audit');
    const result = element('audit-result');
    audit.disabled = !data.episodes.length;
    audit.onclick = async () => {
      audit.disabled = true;
      element('merged').hidden = true;
      result.textContent = '正在解码相机画面并核对关节数据…';
      try {
        const report = await (await request('audit?task=' + task.value + '&arms=' + arms)).json();
        if (requestId !== directoryRevision) return;
        showStats(data.episodes, report);
        result.textContent = '可训练 ' + report.eligible + ' 轮。合并下载时会重新检查全部批次。';
        for (const item of list.children) {
          item.lastElementChild.textContent = ' · ' + (report.results[item.dataset.id]?.reason || '未检查');
        }
        element('merged').href = prefix + 'merged.zip?task=' + task.value + '&arms=' + arms;
        element('merged').hidden = !report.eligible;
      } catch (error) {
        if (requestId === directoryRevision) result.textContent = error.message;
      } finally {
        if (requestId === directoryRevision) audit.disabled = false;
      }
    };
    for (const kind of ['raw', 'dataset']) {
      const path = data[kind + '_path'];
      element(kind + '-path').textContent = path;
      element('copy-' + kind).onclick = async () => {
        try {
          await navigator.clipboard.writeText(path);
          summary.textContent = '已复制目录路径';
        } catch (_) {
          summary.textContent = '可选中上方路径手动复制';
        }
      };
    }
    element('directory-paths').hidden = false;
    list.replaceChildren();
    for (const episode of data.episodes) {
      const item = document.createElement('li');
      const date = new Date(episode.ended_ns / 1e6);
      const time = Number.isFinite(date.valueOf()) && episode.ended_ns > 0 ?
        ' · ' + date.toLocaleString('zh-CN', {hour12: false}) : '';
      item.textContent = describeEpisode(episode) + time;
      if (episode.saved && episode.samples) {
        const button = document.createElement('button');
        button.type = 'button';
        button.textContent = '回放';
        button.setAttribute('aria-controls', 'capture-review');
        button.onclick = () => openReplay(episode, 0, true);
        item.append(' ', button);
      }
      item.dataset.id = episode.id;
      for (const [label, frame] of Object.entries(episode.stages || {})) {
        const jump = document.createElement('button');
        jump.textContent = label;
        jump.onclick = () => openReplay(episode, frame, true);
        item.append(' ', jump);
      }
      item.append(document.createElement('span'));
      list.append(item);
    }
    summary.textContent = data.episodes.length ? '' : '还没有保存的录制';
  } catch (_) {
    if (requestId === directoryRevision && directory.open) summary.textContent = '暂时无法读取采集目录';
  }
}

directory.ontoggle = () => {
  if (directory.open) void loadDirectory();
};

async function loadQuality(id) {
  const panel = element('quality');
  const summary = element('quality-status');
  const list = element('quality-issues');
  qualityId = id;
  panel.dataset.status = '';
  summary.textContent = '正在质检…';
  list.replaceChildren();
  list.hidden = true;
  try {
    const report = await (await request(id + '/quality')).json();
    if (id !== qualityId) return;
    panel.dataset.status = report.status;
    const label = {pass: '质检通过', warn: '质检待复核', fail: '质检未通过'}[report.status];
    summary.textContent = `${label} · ${report.samples} 个样本`;
    for (const issue of report.issues) {
      const item = document.createElement('li');
      if (issue.frame === null) item.textContent = issue.message;
      else {
        const button = document.createElement('button');
        button.type = 'button';
        button.setAttribute('aria-controls', 'capture-review');
        const repeats = issue.count > 1 ? ` · 共 ${issue.count} 处，定位第一处` : '';
        button.textContent = `${issue.seconds.toFixed(2)} 秒 · ${issue.message}${repeats}`;
        button.onclick = () => openReplay(status?.last, issue.frame, true);
        item.append(button);
      }
      list.append(item);
    }
    list.hidden = !report.issues.length;
  } catch (_) {
    if (id !== qualityId) return;
    summary.textContent = '暂时无法读取质检结果';
    const item = document.createElement('li');
    const retry = document.createElement('button');
    retry.type = 'button';
    retry.textContent = '重新质检';
    retry.onclick = () => loadQuality(id);
    item.append(retry);
    list.append(item);
    list.hidden = false;
  }
}

async function update(operation = 'status', payload) {
  if (payload && document.body.dataset.workspace !== 'capture') return;
  if (busy || (!payload && polling)) return;
  if (payload) {
    busy = true;
    revision += 1;
    notice = '';
    render();
  } else polling = true;
  const atRevision = revision;
  try {
    const options = payload && {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(payload)};
    const next = await (await request(operation, options)).json();
    if (operation === 'undo') {
      closeReplay();
      notice = '上一条已移至回收目录，后续导出将排除该轮。';
    }
    if (atRevision === revision) status = next;
  } catch (error) {
    if (payload) notice = error.message;
    else if (atRevision === revision) status = null;
  } finally {
    if (payload) busy = false;
    else polling = false;
    render();
  }
}

element('start').onclick = () => update('start', {
  task: task.value, fruit: task.value === 'pour_water' ? null : element('fruit').value
});
for (const outcome of ['success', 'failure']) {
  element(outcome).onclick = () => update('finish', {id: status.active.id, outcome});
}
element('cancel').onclick = () => {
  if (confirm('取消并丢弃本轮示教？')) update('cancel', {id: status.active.id});
};
element('undo').onclick = () => {
  const last = status?.last;
  if (!last?.saved || status.active || busy) return;
  if (confirm('删除上一条录制？\n' + describeEpisode(last) + '\n编号 ' + last.id.slice(0, 8) +
      '\n将移至回收目录，并从后续导出中排除。已下载的文件不会改变。')) {
    void update('undo', {id: last.id});
  }
};

function stopPlayback() {
  if (playback) clearTimeout(playback.timer);
  playback = undefined;
  element('play').textContent = '播放';
}

function closeReplay() {
  stopPlayback();
  frameRevision += 1;
  replayEpisode = undefined;
  replayLoad = undefined;
  frames = [];
  for (const name of ['overhead', 'left', 'wrist']) element(name).removeAttribute('src');
  imageUrls.forEach(url => URL.revokeObjectURL(url));
  imageUrls = [];
  element('review').hidden = true;
  element('replay').setAttribute('aria-expanded', 'false');
}

function frameOffset(index) {
  const stamp = frames[index]?.timestamp_ns;
  const rate = replayEpisode?.sample_hz;
  return Number.isFinite(stamp) && stamp > 0 && Number.isFinite(firstTimestamp) ?
    Math.max(0, stamp - firstTimestamp) / 1e9 : index / (Number.isFinite(rate) && rate > 0 ? rate : 10);
}

async function loadImage(id, camera, filename) {
  if (typeof filename !== 'string' || !/^(?:overhead|wrist_right|wrist_left)-[0-9]{6,}\.jpg$/.test(filename) ||
      !filename.startsWith(camera + '-')) return null;
  let url;
  try {
    url = URL.createObjectURL(await (await request(id + '/' + filename)).blob());
    const image = new Image();
    image.src = url;
    await image.decode();
    return url;
  } catch (_) {
    if (url) URL.revokeObjectURL(url);
    return null;
  }
}

async function showFrame(index) {
  const frame = frames[index];
  const id = replayEpisode.id;
  const requestId = ++frameRevision;
  element('left-view').hidden = !replayEpisode?.dual;
  const urls = await Promise.all(views.map(({camera}) => loadImage(id, camera, frame?.images?.[camera]?.file)));
  if (requestId !== frameRevision) {
    urls.filter(Boolean).forEach(url => URL.revokeObjectURL(url));
    return false;
  }
  for (const [i, {name, label}] of views.entries()) {
    if (urls[i]) element(name).src = urls[i];
    else element(name).removeAttribute('src');
    element(name + '-label').textContent = urls[i] ? label : label + ' · 画面不可用';
  }
  imageUrls.forEach(url => URL.revokeObjectURL(url));
  imageUrls = urls.filter(Boolean);
  const timeline = element('timeline');
  timeline.value = index;
  element('time').value = `${frameOffset(index).toFixed(2)} 秒 · ${index + 1}/${frames.length}`;
  const angles = values => Array.isArray(values) && values.length === 8 && values.every(Number.isFinite) ?
    values.map(value => value.toFixed(3)).join('  ') : '数据不可用';
  element('positions').textContent = `J1–J7、夹爪电机（rad）\n右臂实测 ${angles(frame?.state?.positions)}\n右臂目标 ${angles(frame?.action?.positions)}${replayEpisode?.dual ? "\n左臂实测 " + angles(frame?.state_left?.positions) + "\n左臂目标 " + angles(frame?.action_left?.positions) : ""}`;
  return true;
}

async function openReplay(episode, index = 0, focusTimeline = false) {
  if (!episode?.id) return;
  const id = episode.id;
  if (replayEpisode && replayEpisode.id !== id) closeReplay();
  stopPlayback();
  replayEpisode = episode;
  notice = '';
  const opening = ++frameRevision;
  try {
    replayLoad ??= (async () => {
      const text = await (await request(id + '/samples.jsonl')).text();
      return text.split('\n').filter(line => line.trim()).map(line => {
        try { return JSON.parse(line); }
        catch (_) { return null; }
      });
    })();
    const loaded = await replayLoad;
    if (opening !== frameRevision) return;
    if (!loaded.length || index >= loaded.length) throw new Error('No replay at this frame');
    frames = loaded;
    firstTimestamp = frames.find(frame => Number.isFinite(frame?.timestamp_ns) && frame.timestamp_ns > 0)?.timestamp_ns;
    element('timeline').max = frames.length - 1;
    if (!await showFrame(index)) return;
    element('review-title').textContent = describeEpisode(episode);
    element('review').hidden = false;
    element('replay').setAttribute('aria-expanded', String(id === status?.last?.id));
    if (focusTimeline) element('timeline').focus();
  } catch (_) {
    if (opening !== frameRevision) return;
    closeReplay();
    notice = '无法回放这一轮，请检查录制文件。';
  }
  render();
}

element('replay').onclick = () => {
  if (replayEpisode && replayEpisode.id === status?.last?.id) closeReplay();
  else void openReplay(status?.last);
};
element('close-replay').onclick = closeReplay;

function replayError() {
  stopPlayback();
  notice = '无法载入回放画面。';
  render();
}

element('timeline').oninput = event => {
  stopPlayback();
  showFrame(Number(event.target.value)).catch(replayError);
};
element('play').onclick = () => {
  if (playback) { stopPlayback(); return; }
  const run = {};
  playback = run;
  const index = Number(element('timeline').value);
  element('play').textContent = '暂停';
  async function advance(frameIndex) {
    if (run !== playback) return;
    const started = performance.now();
    try {
      if (!await showFrame(frameIndex) || run !== playback) return;
    } catch (_) {
      if (run === playback) replayError();
      return;
    }
    const next = frameIndex + 1;
    if (next >= frames.length) { stopPlayback(); return; }
    const delay = (frameOffset(next) - frameOffset(frameIndex)) * 1000;
    run.timer = setTimeout(() => advance(next), Math.max(0, delay - (performance.now() - started)));
  }
  advance(index === frames.length - 1 ? 0 : index);
};

window.addEventListener('workspace-change', () => {
  if (document.body.dataset.workspace !== 'capture') closeReplay();
});
updateTask();
update();
setInterval(update, 750);
