import * as THREE from 'three';
import URDFLoader from '/real-preview/vendor/urdf/URDFLoader.js';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';
import {robotPlacement} from '/real-preview/preview-core.mjs';
import {createXrCameraPanelSource} from '/real-preview/wrist-xr-camera.mjs';
import {WorkspaceLink,frameMessage} from '/workspace_transport.mjs';

const el=id=>document.getElementById(id),view=el('view');
const scene=new THREE.Scene(),camera=new THREE.PerspectiveCamera(46,1,.01,30);
camera.position.set(1.35,.8,1.4);
const renderer=new THREE.WebGLRenderer({alpha:true,antialias:false});
renderer.setPixelRatio(Math.min(devicePixelRatio,1));renderer.xr.enabled=true;renderer.xr.setReferenceSpaceType('local');
renderer.setClearColor(0xf1f5f0,1);view.appendChild(renderer.domElement);
const orbit=new OrbitControls(camera,renderer.domElement);orbit.target.set(0,.18,0);orbit.enableDamping=true;
scene.add(new THREE.HemisphereLight(0xffffff,0x7e8a7d,2.4));
const light=new THREE.DirectionalLight(0xfff9ee,3);light.position.set(2,4,3);scene.add(light);
const grid=new THREE.GridHelper(2,20,0xc6d2c5,0xe0e7dd);grid.position.y=-.025;scene.add(grid);
const robotFrame=new THREE.Group(),xrRobotFrame=new THREE.Group();
const basis=new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().set(0,-1,0,0,0,0,1,0,-1,0,0,0,0,0,0,1));
robotFrame.quaternion.copy(basis);xrRobotFrame.quaternion.copy(basis);xrRobotFrame.visible=false;
scene.add(robotFrame,xrRobotFrame);
let robot=null,xrRobot=null,meshesReady=false,modelFailed=false,info=null,session=null,busy=false,spaceID='',place=false;
let realReady=false,realClient=null,realSession=null;
let positions={},destination={},sampleAt=-Infinity,statusAt=-Infinity,report=null,lastFrame=null,lastRender=0;
let startup=null,measured=null;
const armJoints=['left','right'].flatMap(side=>Array.from({length:7},(_,i)=>`openarm_${side}_joint${i+1}`));
const completePose=pose=>armJoints.every(name=>Number.isFinite(pose?.[name]));
const notice=text=>{el('status').textContent=text;};
const manager=new THREE.LoadingManager();
manager.onError=()=>{modelFailed=true;notice('模型资源未加载完整，请刷新。');};
manager.onLoad=()=>{
  let count=0;robot?.traverse(v=>{if(v.isMesh)count++;});
  meshesReady=count>0&&!modelFailed;
  if(meshesReady&&!xrRobot){
    xrRobot=robot.clone();xrRobotFrame.add(xrRobot);
  }
  el('mesh-state').textContent=meshesReady?'OpenArm 1.0 · 实机结构':'模型资源未就绪';
  el('mesh-state').dataset.meshes=String(count);
};
const loader=new URDFLoader(manager);loader.packages={openarm_description:new URL('./robot-assets',location.href).href};
loader.load('./robot.urdf',loaded=>{
  robot=loaded;robotFrame.add(robot);
},undefined,error=>notice('模型加载失败：'+error.message));

const canvas=document.createElement('canvas');canvas.width=1024;canvas.height=256;
const ctx=canvas.getContext('2d'),texture=new THREE.CanvasTexture(canvas);
const banner=new THREE.Mesh(new THREE.PlaneGeometry(1.15,.29),new THREE.MeshBasicMaterial({map:texture,transparent:true,depthTest:false,depthWrite:false}));
banner.position.set(0,-.37,-1.1);banner.visible=false;banner.renderOrder=10000;camera.add(banner);scene.add(camera);let bannerText='';
const link=new WorkspaceLink({
  onState:message=>{
    const echo=message.headset_time_ms,now=performance.now();
    const age=message.age_ms+now-echo;
    if(!Number.isFinite(age)||age<0||age>300||message.complete!==true||!message.positions)return;
    if(!armJoints.every(n=>Number.isFinite(message.positions[n])))return;
    if(!session||message.simulated!==true)return;
    destination={...message.positions};sampleAt=now-age;
    if(!Object.keys(positions).length)positions={...destination};
  },
  onStatus:message=>{report=message;statusAt=performance.now();notice(message.lines.join('\n'));},
  onClose:()=>{notice('头显数据通道已断开，请退出后重新进入。');void session?.end();}
});
async function loadInfo(){
  try{
    const response=await fetch('/sim/openarm-info',{cache:'no-store',signal:AbortSignal.timeout(3000)});
    if(!response.ok)throw Error('请更新并启动 --sim 服务');
    info=await response.json();
    if(info.protocol!==1||info.mode!=='simulation'||info.actuators!==false||!completePose(info.startup))throw Error('仿真服务或启动预设未就绪');
    el('connection').textContent='1.0 仿真服务在线';
    notice('仿真就绪。进入 VR 后松开双手约半秒，再握持移动。');
  }catch{
    info=null;el('connection').textContent='仿真服务未连接';
    if(!session)notice('等待仿真服务。');
    window.setTimeout(loadInfo,3000);
  }
}
void loadInfo();

async function refreshFeedback(){
  let interval=1000;
  const indicator=el('joint-feedback');
  const showRates = rates => {
    const left=rates?.left;
    const trigger=el('left-trigger'), j8=el('left-j8');
    if(trigger)trigger.textContent=Number.isFinite(left?.trigger)?left.trigger+'%':'—';
    if(j8)j8.textContent=left ? [left.requested,left.sent,left.measured]
      .map(value=>Number.isFinite(value)?value.toFixed(2):'—').join(' / ') : '—';
    if(rates?.left || rates?.right){
      document.body.dataset.following='1';
      if(document.body.dataset.workspace==='auto')window.dispatchEvent(new Event('workbench-occupied'));
    }else delete document.body.dataset.following;
    for(const side of ['left','right']){
      const label=el('ik-'+side), sample=rates?.[side];
      if(label)label.textContent=Number.isFinite(sample?.hz)&&Number.isFinite(sample?.ms)
        ? `${sample.hz} Hz · ${sample.ms.toFixed(1)} ms` : '—';
    }
  };
  try{
    const start=performance.now();
    const response=await fetch('/openarm-feedback',{cache:'no-store',signal:AbortSignal.timeout(1000)});
    if(!response.ok)throw Error('offline');
    const {enabled,sample,startup:preset}=await response.json();
    if(completePose(preset))startup=preset;
    const waiting=startup?'启动预设 · 等待实机反馈':'启动预设未读取';
    el('mode').textContent=measured?'保留最后实测姿态':waiting;
    if(!enabled){showRates();indicator.textContent='未启用';return;}
    interval=250;
    const age=sample?.age_ms+performance.now()-start;
    const sourceLabel={'ros-joint-states':'ROS','can-v1':'CAN','dora-real-v1':'Dora 实机'}[sample?.source];
    if(sourceLabel&&age>=0&&age<500&&
      completePose(sample.positions)){
      measured={...measured,...sample.positions};
      showRates(sample.rates);
      if(sample.source==='dora-real-v1')interval=70;
      el('mode').textContent='实机反馈在线';
      indicator.textContent=`${sourceLabel} · ${Math.round(age)} ms`;
    }else{
      showRates();
      indicator.textContent=measured?'反馈已过期':'等待双臂关节数据';
    }
  }catch{
    el('mode').textContent=measured?'保留最后实测姿态':startup?'启动预设 · 等待实机反馈':'启动预设未读取';
    showRates();
    indicator.textContent='反馈连接断开';
  }finally{window.setTimeout(refreshFeedback,interval);}
}
if(el('joint-feedback'))void refreshFeedback();

async function refreshOfficialEntry(){
  const stateLabel=el('real-state');
  let available=false;
  try{
    const response=await fetch('/dora-real-entry',{cache:'no-store',signal:AbortSignal.timeout(3500)});
    if(!response.ok)throw Error('offline');
    const state=await response.json();
    available=Boolean(state.url);
    if(available&&navigator.xr&&!realClient){
      realClient=(await import('/official-real/ar.js')).startRealXR;
    }
    realReady=available;
    stateLabel.textContent=realReady?(realClient?'官方 Dora 已就绪 · 1.0 跟随方向待验收':'请在 Quest 浏览器启动实机跟随'):'等待官方 Dora 实机入口';
  }catch{
    realReady=false;
    stateLabel.textContent=available?'官方 Dora 客户端未加载，请刷新':'等待官方 Dora 实机入口';
  }finally{
    window.setTimeout(refreshOfficialEntry,3000);
  }
}
void refreshOfficialEntry();

async function enterSimulation(){
  if(document.body.dataset.workspace!=='teleop'||busy||session||realSession||!meshesReady||!info)return;
  busy=true;
  document.body.dataset.xrPending='1';
  const epoch=crypto.randomUUID();spaceID=epoch;report=null;sampleAt=-Infinity;positions={...info.startup};destination={};
  try{
    // Keep the browser gesture: requestSession precedes signaling/network awaits.
    session=await navigator.xr.requestSession('immersive-ar',{requiredFeatures:['local']});
    const current=session;
    current.addEventListener('end',()=>{
      if(session!==current)return;
      session=null;link.close();banner.visible=false;grid.visible=true;orbit.enabled=true;
      delete document.body.dataset.xrActive;
      xrRobotFrame.position.set(0,0,0);xrRobotFrame.quaternion.copy(basis);
      renderer.setClearColor(0xf1f5f0,1);camera.position.set(1.35,.8,1.4);orbit.target.set(0,.18,0);orbit.update();
      lastFrame=null;
      notice('已退出头显会话。首页继续显示实机反馈。');
    },{once:true});
    await renderer.xr.setSession(current);
    if(session!==current)throw Error('已取消进入');
    document.body.dataset.xrActive='1';
    renderer.setClearColor(0,0);grid.visible=false;orbit.enabled=false;banner.visible=true;place=true;
    renderer.xr.getReferenceSpace().addEventListener('reset',()=>{spaceID=crypto.randomUUID();place=true;});
    notice('正在连接官方 WebRTC 数据通道…');
    await link.open('simulation');
    if(session!==current){link.close();throw Error('已取消进入');}
    notice('松开双手约半秒，握持对应手柄移动虚拟模型；B停止。');
  }catch(error){link.close();if(session)await session.end();notice('未进入：'+error.message);}
  finally{busy=false;delete document.body.dataset.xrPending;}
}
el('enter').addEventListener('click',enterSimulation);
el('real').addEventListener('click',async()=>{
  if(document.body.dataset.workspace==='auto'||!realReady||!realClient||busy||session||realSession)return;
  busy=true;
  document.body.dataset.xrPending='1';
  try{
    const current=await navigator.xr.requestSession('immersive-ar');
    realSession=current;
    document.body.dataset.xrActive='1';
    current.addEventListener('end',()=>{
      if(realSession===current)realSession=null;
      delete document.body.dataset.xrActive;
      notice('已退出实机 VR 会话。');
    },{once:true});
    notice('正在连接官方 Dora 实机控制…');
    await realClient(current,createXrCameraPanelSource);
    if(realSession===current)notice('官方 Dora 实机控制已连接。');
  }catch(error){
    await realSession?.end();
    notice('未进入实机跟随：'+error.message);
  }finally{busy=false;delete document.body.dataset.xrPending;}
});
el('stop').addEventListener('click',()=>{link.close();void session?.end();void realSession?.end();});
window.addEventListener('pagehide',()=>{link.close();void realSession?.end();});
new ResizeObserver(()=>{if(!session&&view.clientWidth&&view.clientHeight){camera.aspect=view.clientWidth/view.clientHeight;camera.updateProjectionMatrix();renderer.setSize(view.clientWidth,view.clientHeight);}}).observe(view);

renderer.setAnimationLoop((time,frame)=>{
  const now=performance.now();
  const immersive=Boolean(session&&frame);
  robotFrame.visible=!immersive;xrRobotFrame.visible=immersive;
  if(immersive){
    const reference=renderer.xr.getReferenceSpace();
    if(place){const viewer=frame.getViewerPose(reference);if(viewer){const p=viewer.transform.position,q=viewer.transform.orientation;const pose=robotPlacement([p.x,p.y,p.z],[q.x,q.y,q.z,q.w],true);xrRobotFrame.position.fromArray(pose.position);xrRobotFrame.quaternion.setFromAxisAngle(new THREE.Vector3(0,1,0),pose.yaw).multiply(basis);place=false;}}
    lastFrame=frameMessage(session,reference,frame,time,spaceID);link.send(lastFrame);
  }
  const age=now-sampleAt,fresh=age<300;
  const alpha=info?.mode==='simulation'?1-Math.exp(-Math.min(.05,(now-lastRender)/1000)*35):1;
  lastRender=now;
  for(const [name,value] of Object.entries(destination))positions[name]=(positions[name]??value)+alpha*(value-(positions[name]??value));
  const displayed=measured??startup;
  if(displayed)robot?.setJointValues(displayed);
  if(immersive)xrRobot?.setJointValues(positions);
  const inUse=busy||Boolean(session||realSession);
  el('enter').disabled=document.body.dataset.workspace!=='teleop'||!info||!navigator.xr||!meshesReady||inUse;
  el('real').disabled=document.body.dataset.workspace==='auto'||!realReady||!realClient||inUse;
  if(!immersive && !view.clientWidth)return;
  for(const side of ['left','right'])el(side+'-state').textContent=lastFrame?.['grip_'+side]>.7?'握持中':info?.mode==='simulation'?'虚拟模型 · 保持':'等待握持';
  const text='OpenArm 1.0 · 仿真（不连接实机）\n'+(report?.lines?.[0]||el('status').textContent)+'\n'+(report?.lines?.[2]||'连接中…')+(fresh?'':' · 等待模型更新');
  if(text!==bannerText){ctx.clearRect(0,0,1024,256);ctx.fillStyle='#10251fe8';ctx.fillRect(0,0,1024,256);ctx.fillStyle='#f2fff8';ctx.font='28px sans-serif';text.split('\n').slice(0,3).forEach((line,i)=>ctx.fillText(line,20,48+i*64));texture.needsUpdate=true;bannerText=text;}
  if(!session)orbit.update();renderer.render(scene,camera);
});
