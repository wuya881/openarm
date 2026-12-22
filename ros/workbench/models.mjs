const el = name => document.getElementById('model-' + name);
const task = el('task'), version = el('version'), axis = el('axis');
const status = el('status'), select = el('select'), upload = el('import');
let library = {}, busy = false;

for (const option of document.querySelector('#capture-task').options) task.add(option.cloneNode(true));
function setAxes(width) {
  if (axis.length === width) return;
  axis.replaceChildren();
  for (let i = 0; i < width; i++) {
    const side = i < 8 ? '右' : '左';
    axis.add(new Option(side + (i % 8 === 7 ? '夹爪' : '臂关节 ' + (i % 8 + 1)), i));
  }
}

async function request(path, options) {
  const response = await fetch(path, options);
  const data = await response.json().catch(() => null);
  if (!response.ok || !data) throw new Error(data?.error || '工作台服务未连接');
  return data;
}

function current() {
  return library[task.value]?.versions.find(item => item.version === version.value);
}

function draw() {
  const rows = current()?.trace;
  const canvas = el('chart');
  if (!rows?.length || !canvas.clientWidth) return;
  const width = canvas.clientWidth, height = 200;
  const scale = window.devicePixelRatio || 1;
  canvas.width = width * scale;
  canvas.height = height * scale;
  const ctx = canvas.getContext('2d');
  ctx.scale(scale, scale);
  const index = Number(axis.value);
  const values = rows.flatMap(r => [r[index], r[index + axis.length]]);
  const lo = Math.min(...values) - 0.005, hi = Math.max(...values) + 0.005;
  ctx.font = '11px sans-serif';
  ctx.fillStyle = '#52655e';
  ctx.strokeStyle = '#d5dfda';
  for (let i = 0; i <= 4; i++) {
    const y = 12 + i * 40;
    ctx.fillText((hi - (hi - lo) * i / 4).toFixed(3), 0, y + 4);
    ctx.beginPath(); ctx.moveTo(45, y); ctx.lineTo(width - 8, y); ctx.stroke();
  }
  ctx.fillText('0 s', 45, 194);
  ctx.fillText(((rows.length - 1) / 10).toFixed(1) + ' s', width - 44, 194);
  for (const [offset, color] of [[0, '#136958'], [axis.length, '#b6521a']]) {
    ctx.beginPath();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    rows.forEach((row, i) => {
      const x = 45 + i * (width - 53) / Math.max(1, rows.length - 1);
      const y = 12 + 160 * (hi - row[index + offset]) / (hi - lo);
      ctx.lineTo(x, y);
    });
    ctx.stroke();
  }
  document.querySelector('#chart-label').textContent = '首轮验证 · 前 ' + rows.length + ' 帧 · 角度单位 rad，横轴为时间。';
}

function render() {
  const item = current();
  const selected = library[task.value]?.selected;
  select.disabled = busy || !item || item.version === selected;
  version.disabled = busy || !item;
  el('report').hidden = !item;
  if (!item) {
    status.textContent = '暂无模型。请导入训练电脑用 training.evaluate 生成的 ZIP。';
    return;
  }
  setAxes(item.width || 8);
  status.textContent = selected ? '当前匹配版本 ' + selected.slice(0, 8) : '已导入。选择版本后可用于任务匹配。';
  const stats = [['验证数据', item.episodes + ' 轮 · ' + item.frames + ' 帧'],
    ['关节平均绝对误差', item.arm_mae_rad.toFixed(4) + ' rad'],
    ['夹爪平均绝对误差', item.gripper_mae_rad.toFixed(4) + ' rad']];
  el('metrics').replaceChildren(...stats.map(([label, value]) => {
    const cell = document.createElement('div'), title = document.createElement('strong');
    title.textContent = value;
    cell.append(title, label);
    return cell;
  }));
  draw();
}

function populate(preferred) {
  const group = library[task.value];
  version.replaceChildren();
  for (const item of group?.versions || []) {
    const date = new Date(item.created * 1000).toLocaleDateString('zh-CN');
    version.add(new Option(date + (item.width === 16 ? ' · 双臂 · ' : ' · 右臂 · ') + item.version.slice(0, 8), item.version));
  }
  if (!version.length) version.add(new Option('暂无版本', ''));
  if (preferred || group?.selected) version.value = preferred || group.selected;
  render();
}

async function refresh(operation) {
  if (busy) return;
  busy = upload.disabled = task.disabled = version.disabled = select.disabled = true;
  status.textContent = operation === 'import' ? '正在上传并校验模型…' : '正在读取版本…';
  let error;
  try {
    let preferred;
    if (operation === 'import') {
      const file = el('file').files[0];
      if (!file || file.size > 768 * 1024 ** 2) throw new Error('请选择不超过 768 MiB 的模型包');
      preferred = (await request('/models/import', {method: 'POST', headers: {'Content-Type':'application/zip'}, body:file})).version;
    } else if (operation === 'select') {
      preferred = (await request('/models/select', {method: 'POST', headers: {'Content-Type':'application/json'},
        body: JSON.stringify({task:task.value, version:version.value})})).version;
    }
    library = await request('/models');
    if (preferred) task.value = Object.keys(library).find(key => library[key].versions.some(v => v.version === preferred)) || task.value;
    busy = false;
    populate(preferred);
  } catch (e) {
    error = e.message;
  } finally {
    busy = upload.disabled = task.disabled = false;
    el('file').value = '';
    if (error) { render(); status.textContent = error; }
  }
}

task.onchange = () => populate();
version.onchange = render;
axis.onchange = draw;
select.onclick = () => refresh('select');
upload.onclick = () => el('file').click();
el('file').onchange = () => refresh('import');
window.addEventListener('resize', draw);
window.addEventListener('workspace-change', () => {
  if (document.body.dataset.workspace === 'auto') {
    draw();
    refresh();
  }
});
window.addEventListener('model-match', event => {
  if (busy) return;
  task.value = event.detail.command;
  refresh();
});
refresh();

const check = document.querySelector('#health'), result = document.querySelector('#health-result');
check.onclick = async () => {
  check.disabled = true;
  result.hidden = false;
  result.textContent = '正在检查…';
  try {
    const data = await request('/workbench-check');
    const rows = [['俯视', data.cameras['/camera/head.jpg']], ['左腕', data.cameras['/camera/left-wrist.jpg']],
      ['右腕', data.cameras['/camera/right-wrist.jpg']], ['Dora 入口', data.dora], ['语音服务', data.voice]];
    result.replaceChildren(...rows.map(([name, ok]) => {
      const item = document.createElement('span');
      item.textContent = name + (ok ? ' · 可用' : ' · 未就绪');
      item.className = ok ? 'available' : '';
      return item;
    }), '已选模型 ' + Object.values(data.models).filter(Boolean).length + '/3');
  } catch (e) { result.textContent = e.message; }
  finally { check.disabled = false; }
};
