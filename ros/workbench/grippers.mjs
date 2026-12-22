const root = document.querySelector('#grippers');
const sides = ['left','right'];
const names = {left:'左',right:'右'};
const deg = v => Number.isFinite(v) ? (v*180/Math.PI).toFixed(1)+'°' : '—';
const byId = id => document.getElementById('jaw-'+id);
const fields = [['trigger','前扳机'],['requested','目标角度'],['sent','驱动下发'],['angle','实测角度']];
function card(s) {
  return `<article class="card jaw-card">
    <div class="jaw-head"><strong>${names[s]}夹爪</strong><span id="jaw-${s}-bus" class="jaw-chip">等待反馈</span></div>
    <div class="jaw-face">
      <svg viewBox="0 0 220 142" role="img" aria-label="夹爪开合示意图">
        <g stroke="#a0b6ac" stroke-dasharray="3 4"><path d="M110 5V135M17 84H203"/></g>
        <rect x="78" y="102" width="64" height="30" rx="7" fill="#385852"/>
        <rect x="49" y="85" width="122" height="25" rx="5" fill="#688b82"/>
        <path d="M60 97H160" stroke="#25423f" stroke-width="7" stroke-linecap="round"/>
        <g id="jaw-${s}-fingers" fill="#203f3a">
        ${[-1,1].map(k=>`<g transform="translate(110 0) scale(${k} 1)"><g class="jaw-finger">
        <path d="M0 19L7 13L14 19L20 64L35 76V93H6V73L0 64Z"/>
        <rect x="0" y="22" width="4" height="38" rx="2" fill="#36b493"/>
        <circle cx="21" cy="83" r="4" fill="#cadbd5"/></g></g>`).join('')}
        </g><rect x="101" y="117" width="18" height="4" rx="2" fill="#94d9bf"/>
      </svg>
      <div><small>电机位置 · rad</small><b id="jaw-${s}-rad">—</b><small id="jaw-${s}-age">等待 J8 数据</small></div>
    </div>
    <div class="jaw-data">${fields.map(([key,label])=>`<div><small>${label}</small><b id="jaw-${s}-${key}">—</b></div>`).join('')}</div>
  </article>`;
}
root.innerHTML = `<div class="jaw-head jaw-title"><h2>夹爪诊断与标定</h2>
  <button id="jaw-demo">试用模拟数据</button></div>
  <div class="jaw-note" id="jaw-note" role="status">等待一体机反馈</div>
  <p class="note" id="jaw-probe">左爪正向试动 · 0 至 +0.06 rad（约 3.4°），闭合点未知。请观察实物和实测角度，勿将试动终点记录为闭合点。</p>
  <div class="card panel" id="jaw-passive" style="margin-bottom:16px">
    <div class="jaw-head"><strong>未使能只读标定</strong><button id="jaw-toggle" disabled>开始只读标定</button></div>
    <small id="jaw-help" role="status">仅可在一体机上开启。先退出 VR，再用「OpenArm-关闭实机」。</small>
    <small id="jaw-counts"></small>
    <p id="jaw-error" role="alert" hidden style="color:#973b1c;overflow-wrap:anywhere"></p>
    <small>只监听 CAN，不发控制帧。界面不能确认机械安全，未按现场规程隔离驱动、支撑双臂前请勿接触夹爪。</small>
  </div>
  <div id="jaw-slider" hidden><label>模拟前扳机 <input id="jaw-range" type="range" min="0" max="100" value="35"> <output id="jaw-percent"></output></label></div>
  <div class="jaw-pair">${sides.map(card).join('')}</div>
  <article class="card jaw-cal">
    <div class="jaw-head"><strong>两点标定</strong><div class="jaw-tabs">${sides.map(s=>`<button id="jaw-tab-${s}">${names[s]}夹爪</button>`).join('')}</div></div>
    <p>目视确认空爪已到对应位置且静止后再记录。补偿仅用于本页显示，不写入电机，不改变遥操作或训练数据。</p>
    <div class="jaw-points"><button id="jaw-close">记录闭合点</button><button id="jaw-open">记录张开点</button>
    <div><small>闭合零偏</small><b id="jaw-offset">—</b></div><div><small>张开方向</small><b id="jaw-direction">—</b></div>
    <div><small>补偿后开度</small><b id="jaw-result">—</b></div></div>
    <div class="jaw-actions"><span id="jaw-tip" role="status"></span><button id="jaw-reset">清除本侧标定</button><button id="jaw-export" class="primary">导出诊断记录</button></div>
  </article>`;
let selected='left', demo=false, current={}, at=0, timer, revision=0;
let passive={}, switching=false, failure='';
const points={live:{},demo:{},passive:{}};
const mode=()=>demo?'demo':passive.active?'passive':'live';
const history=[];
const data=()=>points[mode()];
const fresh=s=>Number.isFinite(current[s]?.angle) && (demo || performance.now()-at+current[s].age_ms<(passive.active?250:500));
const recordable=s=>!switching && fresh(s) && (demo || (passive.active && passive.local && !passive.error &&
  current[s].motor==='DISABLED' && current[s].stable && current[s].driver===passive.session));
function calibration(){
  const p=data()[selected]||{}, span=p.open-p.close;
  for(const s of sides) byId('tab-'+s).setAttribute('aria-pressed',s===selected);
  for(const k of ['open','close']){
    byId(k).disabled=!recordable(selected);
    byId(k).textContent='记录'+(k==='open'?'张开':'闭合')+'点'+(Number.isFinite(p[k])?' · '+deg(p[k]):'');
  }
  byId('offset').textContent=deg(p.close);
  const valid=Math.abs(span)>.01;
  byId('direction').textContent=valid?(span<0?'负向':'正向'):'—';
  const ratio=(current[selected]?.angle-p.close)/span;
  byId('result').textContent=valid&&fresh(selected)?(100*ratio).toFixed(1)+'%':'—';
  byId('reset').disabled=!data()[selected];
  byId('export').disabled=!demo&&!failure&&!passive.active&&!history.some(row=>row.mode===mode());
  byId('tip').textContent=!demo&&!passive.active?'实机监测只显示读数。记录端点请先进入未使能只读标定。':!Number.isFinite(span)?'记录两个端点后自动计算，切换左右侧分别保留。':!valid?'两点过近，请重新记录。':span>0?'方向与标准平行夹爪相反，请核对端点。':'已应用本页显示补偿。刷新前可导出记录。';
}
function render(snapshot){
  current=snapshot; at=performance.now();
  const online=sides.filter(s=>snapshot[s]);
  byId('passive').hidden=demo;
  byId('probe').hidden=demo||!!passive.active;
  byId('demo').disabled=!!passive.active||switching;
  byId('toggle').disabled=!passive.local||switching;
  byId('toggle').textContent=passive.active?'结束只读标定':'开始只读标定';
  byId('error').hidden=!failure;
  byId('error').textContent=failure;
  byId('counts').textContent=passive.active&&passive.frames?sides.map(s=>
    names[s]+'侧 '+passive.interfaces[s]+' · J8 累计 '+passive.frames[s]+' 帧').join('  /  '):'';
  byId('help').textContent=passive.active?(passive.error||(!online.length?
    '未收到新鲜的未使能反馈。电机可能未主动上报，请勿手动操作。':
    '本项目实机启动器已锁定。仅在对应侧反馈稳定时可记录，导出后请结束标定。')):
    passive.local?'先退出 VR，使用「OpenArm-关闭实机」。开启后将阻止本项目实机启动器运行。':'请在一体机本地工作台操作。';
  byId('note').textContent=demo?'模拟演示中 · 拖动滑块查看开合，模拟记录与实机分开。':online.length?'只读监测中 · 图形按标准零点示意，请以实物与电机读数为准。':'未收到实机反馈 · 可在一体机工作台查看实时数据，或试用模拟数据。';
  for(const s of sides){
    const v=snapshot[s]||{}, live=Number.isFinite(v.angle);
    const chip=byId(s+'-bus');
    chip.textContent=demo?'模拟数据':!snapshot[s]?'CAN 未知':v.carrier===false?'CAN 断开':live?'CAN 在线 · J8 已使能':'J8 · '+(v.motor||'未知');
    chip.dataset.ok=String(live);
  if(passive.active&&!demo)chip.textContent=live?v.interface+' · 未使能 · '+(v.stable?'稳定':'等待稳定'):'未收到有效反馈';
    byId(s+'-rad').textContent=live?v.angle.toFixed(3):'—';
    byId(s+'-age').textContent=demo?'演示位置':live?'反馈延迟 '+v.age_ms+' ms':'示意图 · 无有效读数';
    for(const [key] of fields) byId(s+'-'+key).textContent=key==='trigger'?(Number.isFinite(v.trigger)?v.trigger+'%':'—'):deg(v[key]);
    const g=byId(s+'-fingers');
    const uncalibrated=s==='left'&&!demo;
    g.style.opacity=live&&!uncalibrated?'1':'.42';
    const gap=live&&!uncalibrated?Math.max(0,Math.min(1,-v.angle/1.0472))*48:34;
    for(const f of g.querySelectorAll('.jaw-finger')) f.setAttribute('transform','translate('+gap+' 0)');
  }
  calibration();
}
function simulate(){
  const t=Number(byId('range').value)/100;
  byId('percent').textContent=Math.round(t*100)+'%';
  const angle=-1.0472*(1-t);
  render(Object.fromEntries(sides.map(s=>[s,{angle:angle+(s==='left'?.04:0),trigger:Math.round(t*100),requested:angle,sent:angle}])));
}
async function poll(id){
  if(id!==revision||document.body.dataset.workspace!=='grippers')return;
  if(demo){simulate();return;}
  const start=performance.now(), snapshot={};
  try{
    const response=await fetch('/openarm-feedback?grippers=1',{cache:'no-store',signal:AbortSignal.timeout(450)});
    if(!response.ok)throw Error();
    const {grippers,sample,passive:state}=await response.json();
    if(id!==revision)return;
    if(state?.session!==passive.session){
      points.passive={};
      history.length=0;
    }
    passive=state||{};
    for(const s of sides){
      const v=passive.active?passive.grippers?.[s]:grippers?.[s];
      if(!v||v.age_ms+performance.now()-start>=(passive.active?250:500)) continue;
      snapshot[s]={...(passive.active?{}:sample?.rates?.[s]),...v,age_ms:Math.ceil(v.age_ms+performance.now()-start)};
      if(data()[s] && data()[s].driver!==v.driver) delete data()[s];
    }
  }catch{}
  if(id!==revision)return;
  if(Object.keys(snapshot).length){
    history.push({mode:mode(),time:new Date().toISOString(),...snapshot});
    if(history.length>300)history.shift();
  }
  render(snapshot);
  timer=setTimeout(()=>poll(id),150);
}
function restart(){
  clearTimeout(timer);revision++;
  byId('slider').hidden=!demo;
  byId('demo').textContent=demo?'退出模拟数据':'试用模拟数据';
  render({});void poll(revision);
}
byId('demo').onclick=()=>{demo=!demo;restart();};
byId('toggle').onclick=async()=>{
  if(switching||!passive.local)return;
  const ending=passive.active;
  if(!confirm(ending?'确认人员已离开机械臂活动范围，已导出所需数据？结束后解除启动锁并清除本次标定。':
    '请确认已关闭实机、停止其他控制程序。此操作只监听 CAN，不会解除电机使能。'))return;
  failure='';switching=true; revision++;clearTimeout(timer);render({});
  try{
    const response=await fetch('/grippers/'+(ending?'end':'begin'),{method:'POST',
      headers:{'X-Gripper-Mode':'passive','X-Gripper-Session':passive.session||''},signal:AbortSignal.timeout(10000)});
    const reply=await response.json().catch(()=>null);
    if(!response.ok||reply?.active!==!ending){
      failure=(reply?.error||'未确认模式切换，请勿接触机械臂。')+' (HTTP '+response.status+')';
    }
  }catch(error){failure='请求未确认（'+error.name+'），正在重新读取状态，请勿接触机械臂。';}
  finally{switching=false;restart();}
};
byId('range').oninput=simulate;
for(const s of sides) byId('tab-'+s).onclick=()=>{selected=s;calibration();};
for(const k of ['open','close']) byId(k).onclick=()=>{
  if(!recordable(selected))return;
  const p=data()[selected]??={};
  p.driver=current[selected].driver;
  p[k]=current[selected].angle;
  calibration();
};
byId('reset').onclick=()=>{delete data()[selected];calibration();};
byId('export').onclick=()=>{
  const a=document.createElement('a');
  const report={mode:demo?'simulation':mode(),unit:'rad',points:data(),samples:demo?[current]:history.filter(row=>row.mode===mode())};
  if(!demo)report.diagnostics={failure,passive};
  a.href=URL.createObjectURL(new Blob([JSON.stringify(report,null,2)],{type:'application/json'}));
  a.download='grippers-'+report.mode+'-'+Date.now()+'.json';a.click();
  setTimeout(()=>URL.revokeObjectURL(a.href),1000);
};
window.addEventListener('workspace-change',()=>{demo=false;restart();});
setInterval(()=>{
  if(demo || document.body.dataset.workspace!=='grippers')return;
  const elapsed=performance.now()-at;
  const expiry=passive.active?250:500;
  if(Object.values(current).some(v=>v.age_ms+elapsed>=expiry)){
    const remaining={};
    for(const [s,v] of Object.entries(current))if(v.age_ms+elapsed<expiry)
      remaining[s]={...v,age_ms:Math.ceil(v.age_ms+elapsed)};
    render(remaining);
  }
},100);
restart();
