import "./style.css";
import "./ros-console.css";
import * as THREE from "three";
import {OrbitControls} from "three/examples/jsm/controls/OrbitControls.js";
import URDFLoader from "urdf-loader";
import {createIcons,Rotate3D,Radio,Box,Focus,Activity,ScrollText,Copy,Trash2,Power,PowerOff,RefreshCw,Move,Keyboard,ArrowUp,ArrowDown,ArrowLeft,ArrowRight,ChevronsUp,ChevronsDown,Square,Route,RotateCcw,Play} from "lucide";
import {RosConnection} from "./ros.js";
import {CartesianTargetPanel} from "./cartesian-target-panel.js";
import {CartesianPreview} from './cartesian-preview.js';
import {HomePanel} from "./home-panel.js";
import {PowerPanel} from "./power.js";
import {JointFeedback,planPowerValid} from "./feedback.js";
import {TelemetryPanel} from "./telemetry.js";
import {validateBridge,executionOutcome,Cancellation,hardwareMode} from "./execution.js";
import {startChanged,buildJointConstraints,buildPoseConstraints,planRequest} from "./motion.js";
import {cartesianPathConstraints,validateCartesianTrajectory} from './cartesian-path.js';
import {canSwitchMode,modeControls,modeLabel} from "./motion-mode.js";
const $=id=>document.getElementById(id);
createIcons({icons:{Rotate3d:Rotate3D,Radio,Box,Focus,Activity,ScrollText,Copy,Trash2,Power,PowerOff,RefreshCw,Move,Keyboard,ArrowUp,ArrowDown,ArrowLeft,ArrowRight,ChevronsUp,ChevronsDown,Square,Route,RotateCcw,Play}});
let robot,ghost,side="left",actual={},targets={},limits={},plan=null,busy=false,verified=false,lastState=0,execution=null,previewTime=0;
let jog,home,cartesianPreview,previewModel,draftGhost;
let controlMode='mock';
const planningSpeed=()=>controlMode==='real'?0.05:0.15;
let planningEpoch=0;
let motionMode='numeric';
const feedback=new JointFeedback();
const telemetry=new TelemetryPanel(feedback,()=>side);
const rows=new Map(),axisHelpers=[];
function log(text){$("log").textContent=(new Date().toLocaleTimeString()+" "+text+"\n"+$("log").textContent).slice(0,6000)}
function status(text){$("status").textContent=text;log(text)}
const scene=new THREE.Scene();scene.background=new THREE.Color(0x292f32);
const camera=new THREE.PerspectiveCamera(40,1,0.01,30);camera.up.set(0,0,1);
const renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));renderer.outputColorSpace=THREE.SRGBColorSpace;$("canvas").append(renderer.domElement);
const controls=new OrbitControls(camera,renderer.domElement);controls.enableDamping=true;
function resetView(){camera.position.set(1.45,1.53,1.26);controls.target.set(0,0,0.43);controls.update()}resetView();
scene.add(new THREE.HemisphereLight(0xffffff,0x6b8190,1.5));const light=new THREE.DirectionalLight(0xffffff,1.8);light.position.set(2,1,4);scene.add(light);
const grid=new THREE.GridHelper(3,30,0x6c7b80,0x414c51);grid.rotation.x=Math.PI/2;scene.add(grid);
const axes=new THREE.Group();axes.name="world-coordinate-axes";scene.add(axes);axisHelpers.push(axes);
for(const [direction,length,color] of [[new THREE.Vector3(1,0,0),1.1,0xc34b45],[new THREE.Vector3(0,1,0),1.1,0x25854b],[new THREE.Vector3(0,0,1),1.2,0x267ad1]]){
 const material=new THREE.MeshBasicMaterial({color,depthTest:false,depthWrite:false,transparent:true,opacity:0.85});
 const negative=0.22,head=0.065;
 const shaft=new THREE.Mesh(new THREE.CylinderGeometry(0.0035,0.0035,length+negative-head,8),material);
 shaft.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),direction);shaft.position.copy(direction).multiplyScalar((length-head-negative)/2);shaft.renderOrder=10;axes.add(shaft);
 const arrow=new THREE.Mesh(new THREE.ConeGeometry(0.018,head,16),material);
 arrow.quaternion.copy(shaft.quaternion);arrow.position.copy(direction).multiplyScalar(length-head/2);arrow.renderOrder=10;axes.add(arrow);
}
function label(text,color){const canvas=document.createElement("canvas");canvas.width=256;canvas.height=64;const c=canvas.getContext("2d");c.font="28px Segoe UI";c.fillStyle=color;c.fillText(text,5,42);const texture=new THREE.CanvasTexture(canvas);const sprite=new THREE.Sprite(new THREE.SpriteMaterial({map:texture,depthTest:false}));sprite.scale.set(0.28,0.07,1);return sprite;}
for(const [text,color,pos] of [["X","#b44b46",[1.16,0,0]],["Y","#398457",[0,1.16,0]],["Z","#367abe",[0,0,1.26]],["world (0,0,0)","#526c7f",[0,0,-0.06]]]){const s=label(text,color);s.position.set(...pos);s.renderOrder=11;scene.add(s);axisHelpers.push(s)}
const targetMarker=new THREE.Mesh(new THREE.SphereGeometry(0.006),new THREE.MeshBasicMaterial({color:0x149ac9}));scene.add(targetMarker);targetMarker.visible=false;
const trail=new THREE.Line(new THREE.BufferGeometry(),new THREE.LineBasicMaterial({color:0x168cbd}));scene.add(trail);trail.visible=false;
new ResizeObserver(()=>{const w=$("canvas").clientWidth,h=$("canvas").clientHeight;renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix()}).observe($("canvas"));
// Read viewport geometry only; the three panels scroll naturally with the page.
function updateWorkspaceLayout(){
 const workspace=document.querySelector('.motion-workspace');
 const workspaceTop=workspace.getBoundingClientRect().top+scrollY;
 document.documentElement.style.setProperty('--model-max-height',Math.max(360,Math.min(900,innerHeight-workspaceTop-12))+'px');
}
const workspaceLayoutObserver=new ResizeObserver(updateWorkspaceLayout);
workspaceLayoutObserver.observe(document.querySelector('.topbar'));
workspaceLayoutObserver.observe($('ros-power'));
workspaceLayoutObserver.observe($('ros-motion'));
window.addEventListener('resize',updateWorkspaceLayout);
updateWorkspaceLayout();
const manager=new THREE.LoadingManager();const meshErrors=[];manager.onError=url=>{meshErrors.push(url);status("网格加载失败："+url)};
const loader=new URDFLoader(manager);loader.packages={openarm_description:"/model/openarm_description/"};
loader.load("/model/openarm.urdf",r=>{robot=r;scene.add(robot);for(const arm of ["left","right"]){const tcp=robot.links["openarm_"+arm+"_hand_tcp"];if(tcp){const helper=new THREE.AxesHelper(0.1);tcp.add(helper);axisHelpers.push(helper);}}for(const [name,j] of Object.entries(robot.joints)){if(j.jointType!=="fixed"&&!j.mimicJoint){limits[name]={lower:j.limit.lower,upper:j.limit.upper};targets[name]=0}}buildSliders();if(fresh())robot.setJointValues(actual);updateTcp(false);$("model-status").textContent="OpenArm 1.0 · 官方 URDF";status("模型已解析，正在载入网格");},undefined,e=>status("模型加载失败："+e.message));
manager.onLoad=()=>{if(robot&&!ghost){
 previewModel=robot.clone();
 ghost=createGhost(0x27c9ff);draftGhost=createGhost(0x27c9ff);
 // 一种颜色（点动青）：同一时刻只有一个虚影可见。
 // Compile both preview variants during model loading, before a ROS session can own a draft.
 renderer.compile(scene,camera);
 ghost.setJointValues(targets);showGhostArm(side);updateGhostVisibility();
}status(meshErrors.length?"部分模型网格未加载，请查看日志":"官方 1.0 模型已就绪，连接 ROS 后同步姿态");window.modelReady=meshErrors.length===0;};
function createGhost(color){
 const model=robot.clone();
 const material=new THREE.MeshBasicMaterial({color,transparent:true,opacity:0.24,depthWrite:false,depthTest:false});
 model.traverse(o=>{if(o.isMesh){o.material=material;o.renderOrder=4;}if(o.type==='AxesHelper')o.visible=false;});
 scene.add(model);return model;
}
function updateGhostVisibility(){
 const enabled=$('ghost').checked,hasDraft=!!jog?.session.goal,numeric=motionMode==='numeric',path=!!plan;
 if(draftGhost){
  // The resting preview follows feedback; only an edited draft owns a target.
  if(!numeric&&!hasDraft){showGhostArm(side,draftGhost);draftGhost.setJointValues(actual);}
  draftGhost.visible=enabled&&!numeric&&!path;
 }
 if(ghost)ghost.visible=enabled&&(numeric||path);
}
function showGhostArm(arm,model=ghost){
 model?.traverse(mesh=>{
  if(!mesh.isMesh)return;
  let link=mesh.parent;while(link&&!link.isURDFLink)link=link.parent;
  mesh.visible=!!link?.name.startsWith(`openarm_${arm}_`);
 });
}
const armNames=()=>Array.from({length:7},(_,i)=>"openarm_"+side+"_joint"+(i+1));
function invalidate(message="目标已变化，请重新规划。",keepCartesian=false){planningEpoch++;plan=null;trail.visible=false;if(!keepCartesian){cartesianPreview?.clear();ghost?.setJointValues(targets);jog?.reset('',false);}else if(jog?.session.phase==='planned'){jog.session.phase='draft';jog.session.reason='';}if(keepCartesian&&!jog?.session.goal)ghost?.setJointValues(actual);$("plan-info").textContent=message;updateButtons();}
function buildSliders(){rows.clear();$("joints").replaceChildren();for(const name of armNames()){if(!limits[name])continue;const row=document.createElement("div");row.className="joint";const label=document.createElement("label"),input=document.createElement("input"),readout=document.createElement("div"),target=document.createElement("span"),feedback=document.createElement("small");label.textContent="J"+name.slice(-1);label.htmlFor=name;input.id=name;input.type="range";input.min=limits[name].lower;input.max=limits[name].upper;input.step=0.005;input.value=targets[name]??0;input.setAttribute("aria-label",(side==="left"?"左臂":"右臂")+label.textContent+"目标角度");readout.className="readout";readout.append(target,feedback);input.oninput=()=>{targets[name]=Number(input.value);invalidate();ghost?.setJointValues(targets);updateReadouts();};row.append(label,input,readout);$("joints").append(row);rows.set(name,{input,target,feedback});}updateReadouts();}
function updateReadouts(){telemetry.render();for(const [name,row] of rows){row.target.textContent=((targets[name]??0)*180/Math.PI).toFixed(1)+"°";row.feedback.textContent=Number.isFinite(actual[name])?(actual[name]*180/Math.PI).toFixed(1)+"° 实际":"— 实际";row.input.value=targets[name]??0;}}
function tcpPose(arm,model=robot){model.updateMatrixWorld(true);const tcp=model.links["openarm_"+arm+"_hand_tcp"];if(!tcp)throw Error("模型缺少夹爪 TCP");const p=tcp.getWorldPosition(new THREE.Vector3()),q=tcp.getWorldQuaternion(new THREE.Quaternion());return {position:p,orientation:{x:q.x,y:q.y,z:q.z,w:q.w}}}
function updateTcp(fill){if(!robot)return;for(const arm of ["left","right"]){const {position:p}=tcpPose(arm);$("tcp-"+arm).textContent=`X ${(p.x*1000).toFixed(1)}  Y ${(p.y*1000).toFixed(1)}  Z ${(p.z*1000).toFixed(1)}`;if(!feedback.fresh(arm))$("tcp-"+arm).textContent="等待新鲜 ROS 反馈";if(fill&&arm===side){$("x").value=p.x.toFixed(4);$("y").value=p.y.toFixed(4);$("z").value=p.z.toFixed(4);}}}
function sync(){Object.assign(targets,actual);showGhostArm(side);ghost?.setJointValues(targets);invalidate("已同步 ROS 实际姿态，请设置目标后规划。");updateReadouts();updateTcp(true);targetMarker.visible=false;}
function switchArm(arm){if(busy||home?.running)return;if(jog?.queueArm(arm))return;power.hideConfirm();side=arm;showGhostArm(side);power.render();$("arm-left").classList.toggle("selected",arm==="left");$("arm-right").classList.toggle("selected",arm==="right");invalidate("已切换手臂，请检查该臂目标后规划。");buildSliders();updateTcp(true);targetMarker.visible=false;for(const a of ["left","right"])$("arm-"+a).setAttribute("aria-pressed",String(a===side));log("当前受控："+(side==="left"?"左臂":"右臂"));}
function fresh(){return feedback.fresh("left")&&feedback.fresh("right")}
function switchMotionMode(next){
 if(next===motionMode||!canSwitchMode({busy,executing:!!execution,homing:!!home?.running}))return;
 if(jog?.locked)jog.reset('已切换输入方式');
 motionMode=next;
 cartesianPreview?.clear();
 invalidate('输入方式已切换，原路径已作废，请重新设置目标。');
 if(next==='jog')ghost?.setJointValues(actual);
 updateGhostVisibility();
 log('输入方式切换为：'+modeLabel(next));
}
function updateButtons(){
updateGhostVisibility();
$("hardware-mode").textContent=controlMode==='real'?`实机 · ${side==='left'?'左臂':'右臂'}${power.state?.features?.trajectory?.[side]===true?'':'（仅反馈）'}`:'虚拟硬件';
$("connect").disabled=busy||!!home?.running;const inputLocked=busy||!!home?.running||!!jog?.locked;const ready=ros.connected&&verified&&fresh()&&!!robot&&!inputLocked&&power.canMove(side);
const ctrl=modeControls(motionMode,{ready,inputLocked}),switching=canSwitchMode({busy,executing:!!execution,homing:!!home?.running});
for(const [mode,pillId] of [['numeric','motion-mode-joint'],['jog','motion-mode-jog']]){const pill=$(pillId),active=motionMode===mode;pill.disabled=!switching;pill.classList.toggle('selected',active);pill.setAttribute('aria-pressed',String(active));$(pillId+'-label').textContent=modeLabel(mode);$('motion-'+mode).hidden=!active;$('motion-'+mode).toggleAttribute('inert',!active);}
$("plan-joint").disabled=!ctrl.numeric.planJoint;$("plan-xyz").disabled=!ctrl.numeric.planXyz;$("execute").disabled=!ready||!plan;$("cancel").disabled=!execution;$("sync").disabled=!ctrl.numeric.sync||!fresh();$("arm-left").disabled=busy||!!home?.running;$("arm-right").disabled=busy||!!home?.running;for(const row of rows.values())row.input.disabled=!ctrl.numeric.inputs;for(const id of ["x","y","z"])$(id).disabled=!ctrl.numeric.inputs;jog?.render();home?.render();updateRosStatus();}
async function verify(){verified=false;power.render();updateButtons();validateBridge(await ros.call("/rosbridge_websocket/get_parameters",{names:["send_action_goals_in_new_thread"]}));const [urdf,hardware,semantic]=await Promise.all([ros.call("/robot_state_publisher/get_parameters",{names:["robot_description"]}),ros.call("/controller_manager/list_hardware_components"),ros.call("/move_group/get_parameters",{names:["robot_description_semantic"]})]);const xml=urdf.values?.[0]?.string_value??"";if(!xml.includes("openarm_v1.0")&&!xml.includes("v10.urdf"))throw Error("ROS 当前不是 1.0，请切换 arm_type:=v1.0");const mode=hardwareMode(hardware.component??[]);const liveDoc=new DOMParser().parseFromString(xml,"application/xml");
const liveRoot=liveDoc.documentElement,localRoot=robot.urdfRobotNode;
const liveJoints=[...liveRoot.children].filter(e=>e.tagName==="joint"),localJoints=[...localRoot.children].filter(e=>e.tagName==="joint");
if(liveJoints.length!==localJoints.length)throw Error("ROS 与网页关节数量不同，请更新模型");
for(const local of localJoints){const name=local.getAttribute("name"),live=liveJoints.find(e=>e.getAttribute("name")===name);
if(!live||live.getAttribute("type")!==local.getAttribute("type"))throw Error("ROS 与网页关节结构不同："+name);
for(const [tag,attr,fallback,numeric] of [["parent","link","",false],["child","link","",false],["origin","xyz","0 0 0",true],["origin","rpy","0 0 0",true],["axis","xyz","1 0 0",true],["limit","lower","0",true],["limit","upper","0",true],["mimic","joint","",false],["mimic","multiplier","1",true],["mimic","offset","0",true]]){
const a=live.querySelector(":scope > "+tag)?.getAttribute(attr)??fallback,b=local.querySelector(":scope > "+tag)?.getAttribute(attr)??fallback;
if(numeric){const x=a.trim().split(/\s+/).map(Number),y=b.trim().split(/\s+/).map(Number);if(x.length!==y.length||x.some((v,i)=>!Number.isFinite(v)||!Number.isFinite(y[i])||Math.abs(v-y[i])>1e-5))throw Error("ROS 与网页坐标或限位不同："+name);}
else if(a!==b)throw Error("ROS 与网页装配关系不同："+name);}}
const srdf=semantic.values?.[0]?.string_value??"";if(!srdf.includes("left_arm")||!srdf.includes("right_arm"))throw Error("MoveIt 双臂规划组不存在");
controlMode=mode;
$('power-details-label').textContent=mode==='real'?'实机 · 双臂 ROS 状态':'虚拟硬件 · 缓冲流程与双臂状态';
$('power-description').textContent=mode==='real'?'当前显示 ROS 生命周期状态，不代表电机供电或抱闸反馈。断电会先受控回到零位再断电，上电后停在零位（本版本不再自动回到下电前的位置）；是否可用以按钮状态为准。一臂断电时只有该臂被禁止运动，另一臂仍可规划与点动，但断电臂的姿态不可信，碰撞检查不可靠。':'下电先停止轨迹、连续确认静止，再失能；上电保持当前位置。操作包括同臂夹爪，可能停止另一臂的轨迹。伺服灯表示虚拟控制器使能，不代表实机供电。抱闸尚未接入。';
$('power-description').dataset.base=$('power-description').textContent;
document.querySelector('.execution-note').textContent=mode==='real'?'取消针对本网页提交的轨迹。断连后轨迹可能继续执行，请到 ROS 核实结果。':'取消将停止 MoveIt 当前轨迹，包括其他界面发起的轨迹。断连后请到 ROS 核实结果。';
if(mode==='real'){await power.refresh();if(power.state?.mode!=='real')throw Error('请在 Ubuntu 启动 bash ~/openarm-web-ros/start-real.sh，实机目标规划服务尚未接通');}
home?.configure(srdf,limits);verified=true;status(mode==='real'?'已验证官方实机，请选择已接入的机械臂规划、预览与执行':'已验证 OpenArm 1.0 与双臂虚拟硬件，可规划运动');updateButtons();}
const ros=new RosConnection(async state=>{if(state==="connected"){$("connection").textContent="已连接";$("connect").textContent="断开";ros.subscribe("/joint_states","sensor_msgs/msg/JointState",100);ros.send({op:"advertise",topic:"/trajectory_execution_event",type:"std_msgs/msg/String"});try{if(!robot)throw Error("模型尚未加载，请稍后重新连接");await power.connect();if(!ros.connected)return;await verify();jog.connect();}catch(e){status(e.message)}}else{home?.disconnect();jog?.disconnect();power.disconnect();verified=false;plan=null;lastState=0;feedback.clear();updateTcp(false);$("connection").textContent=state==="error"?"连接错误":"已断开";$("connect").textContent="连接 ROS";if(execution){status("连接中断，运动执行结果未知，请在 ROS 检查");cancellation.finish();execution=null;busy=false;}else status("ROS 连接已断开，可继续预览模型");}updateButtons();},handleMessage);
const power=new PowerPanel(ros,()=>side,changed=>{if(power?.pending&&jog?.locked)jog.stop("上下电请求");if(changed&&plan&&!execution)invalidate();updateButtons();},log,()=>feedback.motion(side),()=>verified);
jog=new CartesianTargetPanel({
 context:()=>{
  const ready=ros.connected&&verified&&fresh()&&!!robot&&!busy&&!home?.running&&power.canMove(side);
  const pose=ready?tcpPose(side):null;
  return {ready,valid:ros.connected&&fresh()&&!!robot,arm:side,session:power.state?.session,generation:power.state?.generation,actual,
   pose:pose?{position:pose.position.toArray(),orientation:pose.orientation}:null};
 },
 isBusy:()=>busy||!!home?.running,isExecuting:()=>!!execution||!!home?.running,onChange:updateButtons,
 invalidate:message=>invalidate(message,true),
 preview:goal=>cartesianPreview?.update(goal),
 targetChanged:goal=>{
  targetMarker.visible=!!goal;
  if(goal)targetMarker.position.set(...goal.position);
  else {cartesianPreview?.clear();if(ghost&&!plan)ghost.setJointValues(actual);}
  updateGhostVisibility();
 },
 plan:goal=>makePlan('ghost',goal),
 mode:()=>motionMode
});
cartesianPreview=new CartesianPreview({
 context:()=>({...jog.options.context(),editing:jog.session.phase==='editing',limits,anchor:jog.session.anchor?.actual}),
 evaluate:(values,arm)=>{previewModel.setJointValues(values);const pose=tcpPose(arm,previewModel);return {...pose,position:pose.position.toArray()};},
 apply:values=>{showGhostArm(side,draftGhost);draftGhost.setJointValues({...actual,...values});$('ghost').checked=true;updateGhostVisibility();},
 report:text=>{jog.previewStatus=text;jog.render();}
});
home=new HomePanel(ros,{power,isVerified:()=>verified,isFresh:fresh,isBusy:()=>busy||!!jog?.locked,getActual:()=>actual,verify,log:status,onChange:updateButtons,onPreview:selected=>{plan=selected;previewTime=performance.now();drawTrail();},onFinished:()=>{sync();updateButtons();}});
const cancellation=new Cancellation(id=>{ros.send({op:"cancel_action_goal",id,action:"/openarm_web/execute_trajectory"});if(controlMode==='mock')ros.send({op:"publish",topic:"/trajectory_execution_event",msg:{data:"stop"}})});
function handleMessage(d){power.handle(d);jog.handle(d);home.handle(d);if(d.op==="action_feedback"&&d.id===execution)cancellation.retry(d.id);if(d.op==="publish"&&d.topic==="/joint_states"){try{const first=!fresh();actual=feedback.update(d.msg.name,d.msg.position,Date.now(),d.msg);lastState=Date.now();robot?.setJointValues(actual);if(first&&fresh())sync();updateReadouts();updateTcp(false);$("data-status").textContent=`${Object.keys(actual).length} 个关节 · 最后更新 ${new Date().toLocaleTimeString()}`;if(plan&&!busy&&!home.running&&startChanged(plan.start,actual)){invalidate();$("plan-info").textContent="ROS 姿态已变化，原路径过期，请重新规划。";}updateButtons();}catch(e){lastState=0;feedback.clear();updateTcp(false);status(e.message);updateButtons();}}
 if(d.op==="status"&&d.level==="error"){status(d.msg??"ROS 协议错误");if(execution&&d.id===execution){cancellation.finish();execution=null;busy=false;plan=null;updateButtons();}}
 if(d.op==="action_result"&&d.id===execution){const outcome=executionOutcome(d),success=outcome==="success";status(success?"路径执行完成，模型显示 ROS 实际姿态":outcome==="canceled"?"轨迹已中断，模型显示 ROS 停止后的姿态":"执行未成功："+JSON.stringify(d.values));cancellation.finish();execution=null;busy=false;plan=null;sync();$("plan-info").textContent=success?"已执行完成，可设置下一目标。":outcome==="canceled"?"已停止，请从当前姿态重新规划。":"执行结束，请查看日志。";updateButtons();}
}
async function makePlan(kind,cartesianGoal=null){
 if(busy||jog.locked||!verified||!fresh()||!power.canMove(side))return;
 const epoch=++planningEpoch,selectedArm=side,generation=power.state.generation,session=power.state.session;
 const ghostTarget=cartesianGoal?{...cartesianGoal.values}:null;
 busy=true;plan=null;trail.visible=false;if(!cartesianGoal){ghost?.setJointValues(actual);if(jog.session.phase==='planned'){jog.session.phase='draft';jog.session.reason='';}}updateButtons();status("MoveIt 正在规划…");
 try{
  const start={...actual};let constraints;
  if(kind==='ghost'){
   constraints=buildJointConstraints(ghostTarget,armNames(),limits);
   showGhostArm(side,draftGhost);draftGhost.setJointValues({...actual,...ghostTarget});
   targetMarker.position.set(...cartesianGoal.position);targetMarker.visible=true;
  }
  else if(kind==='joint'){constraints=buildJointConstraints(targets,armNames(),limits);}
  else{
   const xyz=cartesianGoal?.position??['x','y','z'].map(id=>$(id).value.trim()===''?NaN:Number($(id).value));
   constraints=buildPoseConstraints('openarm_'+selectedArm+'_hand_tcp',xyz,cartesianGoal?.orientation??tcpPose(side).orientation);
   targetMarker.position.set(...xyz);targetMarker.visible=true;
  }
  const request=planRequest(selectedArm+'_arm',start,constraints,planningSpeed());
  if(cartesianGoal)request.motion_plan_request.path_constraints=cartesianPathConstraints(selectedArm,start,limits);
  const response=await ros.call(controlMode==='real'?'/openarm_web/plan_kinematic_path':'/plan_kinematic_path',request,25000);
  if(controlMode==='real')await power.refresh();
  if(epoch!==planningEpoch||side!==selectedArm)throw Error('目标已取消或变化，请重新规划');
  const result=response.motion_plan_response;
  if(result?.error_code?.val!==1)throw Error('MoveIt 规划失败，错误码 '+result?.error_code?.val+'。请调整目标或当前姿态。');
  const trajectory=result.trajectory;
  if(!trajectory?.joint_trajectory?.points?.length)throw Error('规划没有返回路径');
  if(!planPowerValid(generation,power.state)||session!==power.state.session||!power.canMove(side))throw Error('规划期间控制状态已变化，请重新规划');
  if(!ros.connected||!verified||!fresh()||startChanged(start,actual))throw Error('规划期间当前姿态或连接已变化，请重新规划');
  if(cartesianGoal)validateCartesianTrajectory(trajectory,selectedArm,start,limits,ghostTarget);
  plan={trajectory,start:{...actual},side:selectedArm,generation,session,createdAt:Date.now(),source:cartesianGoal?'jog':kind};
  previewTime=performance.now();drawTrail();
  if(cartesianGoal&&draftGhost){draftGhost.setJointValues({...actual,...ghostTarget});$('ghost').checked=true;}
  const duration=trajectory.joint_trajectory.points.at(-1).time_from_start;
  $('plan-info').textContent=`${cartesianGoal?'虚影位置':'目标'}规划成功：${trajectory.joint_trajectory.points.length} 个路径点，约 ${(duration.sec+duration.nanosec/1e9).toFixed(1)} 秒。${cartesianGoal?'在下方点击执行；虚影保持目标姿态。':'在下方点击执行；青色虚影沿路径预览。'}${controlMode==='real'?' 30 秒内确认执行，超时需重新规划。':''}`;
  status('规划成功，检查预览后可执行');return plan;
 }catch(error){if(epoch===planningEpoch){plan=null;trail.visible=false;if(ghostTarget)draftGhost?.setJointValues({...actual,...ghostTarget});status(error.message);$('plan-info').textContent=error.message;}if(cartesianGoal)throw error;}
 finally{busy=false;updateButtons();}
}
function drawTrail(){showGhostArm(plan.side);const points=[];for(const p of plan.trajectory.joint_trajectory.points){ghost.setJointValues(actual);plan.trajectory.joint_trajectory.joint_names.forEach((n,i)=>ghost.setJointValue(n,p.positions[i]));ghost.updateMatrixWorld(true);points.push(ghost.links["openarm_"+plan.side+"_hand_tcp"].getWorldPosition(new THREE.Vector3()));}trail.geometry.dispose();trail.geometry=new THREE.BufferGeometry().setFromPoints(points);trail.visible=true;}
async function execute(){
 if(!plan||busy||jog.locked||!power.canMove(side))return;
 const selected=plan,epoch=planningEpoch;busy=true;updateButtons();
 try{
  await verify();await power.refresh();
  if(plan!==selected||epoch!==planningEpoch||side!==selected.side)throw Error('路径已取消或目标已变化，请重新规划');
  if(controlMode==='real'&&Date.now()-selected.createdAt>=30000)throw Error('规划已超过 30 秒，请重新规划');
  if(!power.canMove(side)||!planPowerValid(selected.generation,power.state)||selected.session!==power.state.session)throw Error('目标臂未使能、控制端切换或规划版本已过期，请重新规划');
  if(!ros.connected||!verified||!fresh()||startChanged(selected.start,actual))throw Error('规划起点已过期，请重新规划');
  execution='execute-'+Date.now();cancellation.begin(execution);
  ros.send({op:'send_action_goal',id:execution,action:'/openarm_web/execute_trajectory',action_type:'moveit_msgs/action/ExecuteTrajectory',args:{trajectory:selected.trajectory},feedback:true});
  status('ROS 正在执行规划路径…');$('plan-info').textContent='执行中，实际姿态由 ROS 反馈更新。';updateButtons();
 }catch(error){cancellation.finish();execution=null;busy=false;invalidate(error.message);status(error.message);}
}
$("connect").onclick=()=>{if(ros.connected){jog.disconnect();ros.close();power.disconnect();verified=false;plan=null;lastState=0;feedback.clear();updateTcp(false);$("connection").textContent="已断开";$("connect").textContent="连接 ROS";updateButtons();}else{try{$("connection").textContent="连接中…";ros.connect($("url").value.trim())}catch(e){status(e.message)}}};
$("arm-left").onclick=()=>switchArm("left");$("arm-right").onclick=()=>switchArm("right");$("sync").onclick=sync;$("plan-joint").onclick=()=>makePlan("joint");$("plan-xyz").onclick=()=>makePlan("xyz");$("execute").onclick=()=>execute();$("motion-mode-joint").onclick=()=>switchMotionMode('numeric');$("motion-mode-jog").onclick=()=>switchMotionMode('jog');$("cancel").onclick=()=>{if(execution){cancellation.request();status("已请求停止当前 MoveIt 轨迹，等待 ROS 执行结果");}};
for(const id of ["x","y","z"])$(id).oninput=()=>{if(plan&&plan.source!=='jog')invalidate('下方坐标目标已变化，请重新规划。',true);};$("reset-view").onclick=resetView;$("axes").onchange=()=>axisHelpers.forEach(a=>a.visible=$("axes").checked);$("ghost").onchange=updateGhostVisibility;
setInterval(()=>{power.render();updateTcp(false);if(execution&&ros.connected)cancellation.retry(execution);if(lastState&&!fresh()){$("data-status").textContent="关节数据已超过 2.5 秒未更新";invalidate('关节反馈已过期，请重新同步和规划。');}if(plan&&!busy&&controlMode==='real'&&Date.now()-plan.createdAt>=30000)invalidate('规划已超过 30 秒，请重新规划。');updateButtons();},500);
function animate(now){requestAnimationFrame(animate);if(plan&&ghost&&plan.source!=='jog'){const jt=plan.trajectory.joint_trajectory,points=jt.points,duration=points.at(-1).time_from_start.sec+points.at(-1).time_from_start.nanosec/1e9,t=((now-previewTime)/1000)%(duration+1);let i=points.findIndex(p=>p.time_from_start.sec+p.time_from_start.nanosec/1e9>=t);if(i<0)i=points.length-1;const b=points[i],a=points[Math.max(0,i-1)],ta=a.time_from_start.sec+a.time_from_start.nanosec/1e9,tb=b.time_from_start.sec+b.time_from_start.nanosec/1e9,alpha=tb>ta?THREE.MathUtils.clamp((t-ta)/(tb-ta),0,1):1;ghost.setJointValues(actual);jt.joint_names.forEach((n,j)=>ghost.setJointValue(n,THREE.MathUtils.lerp(a.positions[j],b.positions[j],alpha)));}controls.update();renderer.render(scene,camera);}requestAnimationFrame(animate);updateButtons();
window.openarmDebug={get planningSpeed(){return planningSpeed()},get motionMode(){return motionMode},get robot(){return robot},get ghost(){return ghost},get draftGhost(){return draftGhost},get pathGhost(){return ghost},get actual(){return actual},get verified(){return verified},get plan(){return plan},get busy(){return busy},get power(){return power.state},get jog(){return jog}};
let historyConnection=null;
window.addEventListener('pagehide',()=>{
 historyConnection=ros.connected?$('url').value.trim():null;
 if(execution&&ros.connected)cancellation.request();
 home?.disconnect();ros.close();power.disconnect();verified=false;feedback.clear();lastState=0;
 cancellation.finish();execution=null;busy=false;
 invalidate('页面已离开，返回后需重新读取 ROS 状态。');
});
window.addEventListener('pageshow',event=>{
 if(!event.persisted||!historyConnection)return;
 const url=historyConnection;historyConnection=null;
 if(!ros.connected)ros.connect(url);
});
document.addEventListener('visibilitychange',()=>{
 power.hideConfirm();home?.dismiss();
 if(!execution&&!home?.running)invalidate('页面已切换，请基于新鲜 ROS 状态重新规划。');
 if(!document.hidden&&ros.connected)void power.refresh();
});



$("copy-log").onclick=async()=>{try{await navigator.clipboard.writeText($("log").textContent);$("status").textContent="日志已复制";}catch{status("无法复制日志，请手动选择日志文字");}};
$("clear-log").onclick=()=>{$("log").textContent="";$("status").textContent="日志已清空";};
function updateRosStatus(){telemetry.render();const state=power.state,coordinatorLive=ros.connected&&!!state&&power.age<2500;if(!ros.connected)$("data-status").textContent="ROS 已断开，显示最后姿态；等待新鲜反馈";$("clock").textContent=new Date().toLocaleTimeString();$("motion-light").dataset.moving=String(ros.connected&&(!!execution||state?.owner==="motion"));$("motion-state").textContent=!ros.connected?"未连接 ROS":!coordinatorLive?"等待协调服务":state?.latched_error?"状态异常":!verified?"运动核验未通过":!power.ready?"协调服务未就绪":state?.busy?(state.owner==="motion"?"运动中":"上下电切换中"):!fresh()?"等待反馈":"ROS 已就绪";$("coordinator-status").textContent=coordinatorLive?"协调服务已连接":"等待协调服务";}
setInterval(updateRosStatus,500);updateRosStatus();
