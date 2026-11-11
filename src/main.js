import "./style.css";
import "./ros-console.css";
import {LoadingManager} from "three";
import URDFLoader from "urdf-loader";
import {createIcons,Rotate3D,Radio,Box,Focus,Activity,ScrollText,Copy,Trash2,Power,PowerOff,RefreshCw,Move,Keyboard,ArrowUp,ArrowDown,ArrowLeft,ArrowRight,ChevronsUp,ChevronsDown,Square,Route,RotateCcw,Play} from "lucide";
import {RosConnection} from "./ros.js";
import {CartesianTargetPanel} from "./cartesian-target-panel.js";
import {CartesianPreview} from './cartesian-preview.js';
import {HomePanel} from "./home-panel.js";
import {gripperName,gripperTargets,gripperConstraints,gripperReady} from './gripper.js';
import {PowerPanel} from "./power.js";
import {JointFeedback,planPowerValid} from "./feedback.js";
import {TelemetryPanel} from "./telemetry.js";
import {executionOutcome,Cancellation} from "./execution.js";
import {createRobotWorkspace,robotTcpPose,showRobotArm} from "./robot-workspace.js";
import {verifyRobot} from "./robot-verification.js";
import {startChanged,jointTargetsFromFeedback,targetsAfterExecution,buildJointConstraints,buildPoseConstraints,planRequest} from "./motion.js";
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
let gripperGoals={};
const feedback=new JointFeedback();
const telemetry=new TelemetryPanel(feedback,()=>side);
const rows=new Map();
function log(text){$("log").textContent=(new Date().toLocaleTimeString()+" "+text+"\n"+$("log").textContent).slice(0,6000)}
function status(text){$("status").textContent=text;log(text)}
const workspace=createRobotWorkspace($("canvas"));
const {scene,axisHelpers,targetMarker,trail,resetView}=workspace;
// Read viewport geometry only; the three panels scroll naturally with the page.
function updateWorkspaceLayout(){
 const workspace=document.querySelector('.motion-workspace');
 const workspaceTop=workspace.getBoundingClientRect().top+scrollY;
 document.documentElement.style.setProperty('--model-max-height',Math.max(360,Math.min(760,innerHeight-workspaceTop-18))+'px');
}
const workspaceLayoutObserver=new ResizeObserver(updateWorkspaceLayout);
workspaceLayoutObserver.observe(document.querySelector('.topbar'));
workspaceLayoutObserver.observe($('ros-power'));
workspaceLayoutObserver.observe($('ros-motion'));
window.addEventListener('resize',updateWorkspaceLayout);
updateWorkspaceLayout();
const manager=new LoadingManager();const meshErrors=[];manager.onError=url=>{meshErrors.push(url);status("网格加载失败："+url)};
const loader=new URDFLoader(manager);loader.packages={openarm_description:"/model/openarm_description/"};
loader.load("/model/openarm.urdf",r=>{robot=r;scene.add(robot);workspace.addTcpAxes(robot);for(const [name,j] of Object.entries(robot.joints)){if(j.jointType!=="fixed"&&!j.mimicJoint){limits[name]={lower:j.limit.lower,upper:j.limit.upper};targets[name]=0}}buildSliders();if(fresh())robot.setJointValues(actual);updateTcp(false);$("model-status").textContent="OpenArm 1.0 · 官方 URDF";status("模型已解析，正在载入网格");},undefined,e=>status("模型加载失败："+e.message));
manager.onLoad=()=>{if(robot&&!ghost){
 previewModel=robot.clone();
 ghost=workspace.createGhost(robot,0x27c9ff);draftGhost=workspace.createGhost(robot,0x27c9ff);
 // 一种颜色（点动青）：同一时刻只有一个虚影可见。
 // Compile both preview variants during model loading, before a ROS session can own a draft.
 workspace.compile();
 ghost.setJointValues(targets);showGhostArm(side);updateGhostVisibility();
}status(meshErrors.length?"部分模型网格未加载，请查看日志":"官方 1.0 模型已就绪，连接 ROS 后同步姿态");window.modelReady=meshErrors.length===0;};
function updateGhostVisibility(){
 const enabled=$('ghost').checked,hasDraft=!!jog?.session.goal,numeric=motionMode==='numeric',path=!!plan;
 if(draftGhost){
  // The resting preview follows feedback; only an edited draft owns a target.
  if(!numeric&&!hasDraft){showGhostArm(side,draftGhost);draftGhost.setJointValues(actual);}
  draftGhost.visible=enabled&&!numeric&&!path;
 }
 if(ghost)ghost.visible=enabled&&(numeric||path);
}
function showGhostArm(arm,model=ghost){showRobotArm(model,arm);}
const armNames=(arm=side)=>Array.from({length:7},(_,i)=>"openarm_"+arm+"_joint"+(i+1));
function invalidate(message="目标已变化，请重新规划。",keepCartesian=false){planningEpoch++;plan=null;trail.visible=false;if(!keepCartesian){cartesianPreview?.clear();ghost?.setJointValues(targets);jog?.reset('',false);}else if(jog?.session.phase==='planned'){jog.session.phase='draft';jog.session.reason='';}if(keepCartesian&&!jog?.session.goal)ghost?.setJointValues(actual);$("plan-info").textContent=message;updateButtons();}
function buildSliders(){rows.clear();$("joints").replaceChildren();for(const name of armNames()){if(!limits[name])continue;const row=document.createElement("div");row.className="joint";const label=document.createElement("label"),input=document.createElement("input"),readout=document.createElement("div"),target=document.createElement("span"),feedback=document.createElement("small");label.textContent="J"+name.slice(-1);label.htmlFor=name;input.id=name;input.type="range";input.min=limits[name].lower;input.max=limits[name].upper;input.step=0.005;input.value=targets[name]??0;input.setAttribute("aria-label",(side==="left"?"左臂":"右臂")+label.textContent+"目标角度");readout.className="readout";readout.append(target,feedback);input.oninput=()=>{targets[name]=Number(input.value);invalidate();ghost?.setJointValues(targets);updateReadouts();};row.append(label,input,readout);$("joints").append(row);rows.set(name,{input,target,feedback});}updateReadouts();}
function updateReadouts(){telemetry.render();for(const [name,row] of rows){row.target.textContent=((targets[name]??0)*180/Math.PI).toFixed(1)+"°";row.feedback.textContent=Number.isFinite(actual[name])?(actual[name]*180/Math.PI).toFixed(1)+"° 实际":"— 实际";row.input.value=targets[name]??0;}}
function tcpPose(arm,model=robot){return robotTcpPose(model,arm);}
function updateTcp(fill){if(!robot)return;for(const arm of ["left","right"]){const {position:p}=tcpPose(arm);$("tcp-"+arm).textContent=`X ${(p.x*1000).toFixed(1)}  Y ${(p.y*1000).toFixed(1)}  Z ${(p.z*1000).toFixed(1)}`;if(!feedback.fresh(arm))$("tcp-"+arm).textContent="等待新鲜 ROS 反馈";if(fill&&arm===side){$("x").value=p.x.toFixed(4);$("y").value=p.y.toFixed(4);$("z").value=p.z.toFixed(4);}}}
function sync(){
 const names=['left','right'].flatMap(arm=>armNames(arm));
 const next=jointTargetsFromFeedback(actual,names,limits),adjusted=names.filter(name=>next[name]!==actual[name]);
 Object.assign(targets,next);showGhostArm(side);ghost?.setJointValues(targets);
 const message=adjusted.length?`已同步；${adjusted.join('、')} 的微小越界目标已收回合法边界，实际反馈保持原值，请检查目标后规划。`:"已同步 ROS 实际姿态，请设置目标后规划。";
 invalidate(message);if(adjusted.length)log(message);
 updateReadouts();updateTcp(true);targetMarker.visible=false;
}
function switchArm(arm){if(busy||home?.running)return;if(jog?.queueArm(arm))return;power.hideConfirm();side=arm;showGhostArm(side);power.render();$("arm-left").classList.toggle("selected",arm==="left");$("arm-right").classList.toggle("selected",arm==="right");invalidate("已切换手臂，请检查该臂目标后规划。");buildSliders();updateTcp(true);targetMarker.visible=false;for(const a of ["left","right"])$("arm-"+a).setAttribute("aria-pressed",String(a===side));log("当前受控："+(side==="left"?"左臂":"右臂"));}
function fresh(){return feedback.fresh("left")&&feedback.fresh("right")}
function canGrip(){return !!(gripperGoals[side]&&gripperReady(power.state,side,feedback.measurement(gripperName(side),'position')));}
function renderGripper(ready){
 const measurement=feedback.measurement(gripperName(side),'position');
 $('gripper-actual').textContent=measurement.state==='live'?`实际单指行程 ${(measurement.value*1000).toFixed(1)} mm`:'等待新鲜夹爪反馈';
 for(const id of ['gripper-open','gripper-close'])$(id).disabled=!ready||!canGrip();
 $('gripper-note').textContent=!gripperGoals[side]?'等待官方夹爪开合配置。':power.state?.features?.gripper?.[side]!==true?'协调服务未开放该夹爪，请更新服务并核实夹爪控制器。':'先规划再执行；位置控制，夹紧力未标定。';
}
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
renderGripper(ready);
const ctrl=modeControls(motionMode,{ready,inputLocked}),switching=canSwitchMode({busy,executing:!!execution,homing:!!home?.running});
for(const [mode,pillId] of [['numeric','motion-mode-joint'],['jog','motion-mode-jog']]){const pill=$(pillId),active=motionMode===mode;pill.disabled=!switching;pill.classList.toggle('selected',active);pill.setAttribute('aria-pressed',String(active));$(pillId+'-label').textContent=modeLabel(mode);$('motion-'+mode).hidden=!active;$('motion-'+mode).toggleAttribute('inert',!active);}
$("plan-joint").disabled=!ctrl.numeric.planJoint;$("plan-xyz").disabled=!ctrl.numeric.planXyz;$("execute").disabled=!ready||!plan;$("cancel").disabled=!execution;$("sync").disabled=!ctrl.numeric.sync||!fresh();$("arm-left").disabled=busy||!!home?.running;$("arm-right").disabled=busy||!!home?.running;for(const row of rows.values())row.input.disabled=!ctrl.numeric.inputs;for(const id of ["x","y","z"])$(id).disabled=!ctrl.numeric.inputs;jog?.render();home?.render();updateRosStatus();}
async function verify(){
 verified=false;power.render();updateButtons();
 const {mode,srdf}=await verifyRobot(ros,robot.urdfRobotNode);
controlMode=mode;
$('power-details-label').textContent=mode==='real'?'实机 · 双臂 ROS 状态':'虚拟硬件 · 缓冲流程与双臂状态';
$('power-description').textContent=mode==='real'?'当前显示 ROS 生命周期状态，不代表电机供电或抱闸反馈。断电会先受控回到零位再断电，上电后停在零位（本版本不再自动回到下电前的位置）；是否可用以按钮状态为准。一臂断电时只有该臂被禁止运动，另一臂仍可规划与点动，但断电臂的姿态不可信，碰撞检查不可靠。':'下电先停止轨迹、连续确认静止，再失能；上电保持当前位置。操作包括同臂夹爪，可能停止另一臂的轨迹。伺服灯表示虚拟控制器使能，不代表实机供电。抱闸尚未接入。';
$('power-description').dataset.base=$('power-description').textContent;
document.querySelector('.execution-note').textContent=mode==='real'?'取消针对本网页提交的轨迹。断连后轨迹可能继续执行，请到 ROS 核实结果。':'取消将停止 MoveIt 当前轨迹，包括其他界面发起的轨迹。断连后请到 ROS 核实结果。';
if(mode==='real'){await power.refresh();if(power.state?.mode!=='real')throw Error('请在 Ubuntu 启动 bash ~/openarm-web-ros/start-real.sh，实机目标规划服务尚未接通');}
home?.configure(srdf,limits);
gripperGoals={};
const semantics=new DOMParser().parseFromString(srdf,'application/xml');
const states=[...semantics.querySelectorAll('group_state')].map(s=>({name:s.getAttribute('name'),group:s.getAttribute('group'),joints:[...s.querySelectorAll('joint')].map(j=>({name:j.getAttribute('name'),value:j.getAttribute('value')}))}));
for(const arm of ['left','right']){try{gripperGoals[arm]=gripperTargets(states,limits,arm);}catch{}}
verified=true;status(mode==='real'?'已验证官方实机，请选择已接入的机械臂规划、预览与执行':'已验证 OpenArm 1.0 与双臂虚拟硬件，可规划运动');updateButtons();}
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
home=new HomePanel(ros,{power,isVerified:()=>verified,isFresh:fresh,isBusy:()=>busy||!!jog?.locked,getActual:()=>actual,getFeedback:()=>({positions:feedback.positions,received:feedback.received}),verify,log:status,onChange:updateButtons,onPreview:selected=>{plan=selected;previewTime=performance.now();drawTrail();},onFinished:()=>{
 const done=home.sequence.phase==='done';
 if(done)for(const arm of home.activeArms)for(const name of [...armNames(arm),gripperName(arm)])targets[name]=home.targets[name];
 invalidate(done?'手臂与夹爪已核验到位；目标保持官方启动姿态。':'归位未完成，请查看操作记录中的偏差；未将实际下垂姿态保存为目标。');
 showGhostArm(side);ghost?.setJointValues(targets);updateReadouts();updateTcp(true);updateButtons();
}});
const cancellation=new Cancellation(id=>{ros.send({op:"cancel_action_goal",id,action:"/openarm_web/execute_trajectory"});if(controlMode==='mock')ros.send({op:"publish",topic:"/trajectory_execution_event",msg:{data:"stop"}})});
function handleMessage(d){power.handle(d);jog.handle(d);const jointsMessage=d.op==="publish"&&d.topic==="/joint_states";if(!jointsMessage)home.handle(d);if(d.op==="action_feedback"&&d.id===execution)cancellation.retry(d.id);if(jointsMessage){try{const first=!fresh();actual=feedback.update(d.msg.name,d.msg.position,Date.now(),d.msg);lastState=Date.now();home.handle(d);robot?.setJointValues(actual);if(first&&fresh())sync();updateReadouts();updateTcp(false);$("data-status").textContent=`${Object.keys(actual).length} 个关节 · 最后更新 ${new Date().toLocaleTimeString()}`;if(plan&&!busy&&!home.running&&startChanged(plan.start,actual)){invalidate();$("plan-info").textContent="ROS 姿态已变化，原路径过期，请重新规划。";}updateButtons();}catch(e){lastState=0;feedback.clear();updateTcp(false);status(e.message);updateButtons();}}
 if(d.op==="status"&&d.level==="error"){status(d.msg??"ROS 协议错误");if(execution&&d.id===execution){cancellation.finish();execution=null;busy=false;plan=null;updateButtons();}}
 if(d.op==="action_result"&&d.id===execution){
  const outcome=executionOutcome(d),success=outcome==="success",completed=plan;
  status(success?"控制器报告执行完成，模型显示 ROS 实际姿态":outcome==="canceled"?"轨迹已中断，模型显示 ROS 停止后的姿态":"执行未成功："+JSON.stringify(d.values));
  cancellation.finish();execution=null;busy=false;plan=null;
  if(success&&completed){Object.assign(targets,targetsAfterExecution(targets,completed.trajectory));invalidate();ghost?.setJointValues(targets);updateReadouts();updateTcp(true);}else sync();
  $("plan-info").textContent=success?"控制器执行已结束；目标保留规划值，请对照实际角度检查到位情况。":outcome==="canceled"?"已停止，请从当前姿态重新规划。":"执行结束，请查看日志。";updateButtons();
 }
}
async function makePlan(kind,cartesianGoal=null){
 if(busy||jog.locked||!verified||!fresh()||!power.canMove(side))return;
 const gripAction=kind.startsWith('gripper-')?kind.slice(8):null;
 if(gripAction&&!canGrip())return;
 const epoch=++planningEpoch,selectedArm=side,generation=power.state.generation,session=power.state.session;
 const ghostTarget=cartesianGoal?{...cartesianGoal.values}:null;
 busy=true;plan=null;trail.visible=false;if(!cartesianGoal){ghost?.setJointValues(actual);if(jog.session.phase==='planned'){jog.session.phase='draft';jog.session.reason='';}}updateButtons();status("MoveIt 正在规划…");
 try{
  const start={...actual};let constraints;
  if(gripAction){constraints=gripperConstraints(selectedArm,gripperGoals[selectedArm][gripAction],limits);}
  else if(kind==='ghost'){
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
  const request=planRequest(selectedArm+(gripAction?'_gripper':'_arm'),start,constraints,planningSpeed());
  if(cartesianGoal)request.motion_plan_request.path_constraints=cartesianPathConstraints(selectedArm,start,limits);
  const response=await ros.call(controlMode==='real'?'/openarm_web/plan_kinematic_path':'/plan_kinematic_path',request,25000);
  if(controlMode==='real')await power.refresh();
  if(epoch!==planningEpoch||side!==selectedArm)throw Error('目标已取消或变化，请重新规划');
  const result=response.motion_plan_response;
  if(result?.error_code?.val!==1)throw Error('MoveIt 规划失败，错误码 '+result?.error_code?.val+'。请调整目标或当前姿态。');
  const trajectory=result.trajectory;
  if(!trajectory?.joint_trajectory?.points?.length)throw Error('规划没有返回路径');
  if(gripAction){
   const jt=trajectory.joint_trajectory,name=gripperName(selectedArm),target=gripperGoals[selectedArm][gripAction];
   if(jt.joint_names.length!==1||jt.joint_names[0]!==name||jt.points.some(p=>p.positions.length!==1||!Number.isFinite(p.positions[0])||p.positions[0]<limits[name].lower||p.positions[0]>limits[name].upper)||Math.abs(jt.points.at(-1).positions[0]-target)>.0001)throw Error('夹爪规划包含无效目标或其他关节，拒绝执行');
  }
  if(!planPowerValid(generation,power.state)||session!==power.state.session||!power.canMove(side))throw Error('规划期间控制状态已变化，请重新规划');
  if(!ros.connected||!verified||!fresh()||startChanged(start,actual))throw Error('规划期间当前姿态或连接已变化，请重新规划');
  if(cartesianGoal)validateCartesianTrajectory(trajectory,selectedArm,start,limits,ghostTarget);
  plan={trajectory,start:{...actual},side:selectedArm,generation,session,createdAt:Date.now(),source:cartesianGoal?'jog':kind};
  previewTime=performance.now();drawTrail();
  if(cartesianGoal&&draftGhost){draftGhost.setJointValues({...actual,...ghostTarget});$('ghost').checked=true;}
  const duration=trajectory.joint_trajectory.points.at(-1).time_from_start;
  $('plan-info').textContent=`${cartesianGoal?'虚影位置':'目标'}规划成功：${trajectory.joint_trajectory.points.length} 个路径点，约 ${(duration.sec+duration.nanosec/1e9).toFixed(1)} 秒。${cartesianGoal?'在下方点击执行；虚影保持目标姿态。':'在下方点击执行；青色虚影沿路径预览。'}${controlMode==='real'?' 30 秒内确认执行，超时需重新规划。':''}`;
  if(gripAction)$('plan-info').textContent=`${selectedArm==='left'?'左':'右'}夹爪${gripAction==='open'?'张开':'闭合'}已规划；仅改变手指，检查预览后点击下方执行。位置控制不保证夹持力。`;
  status('规划成功，检查预览后可执行');return plan;
 }catch(error){if(epoch===planningEpoch){plan=null;trail.visible=false;if(ghostTarget)draftGhost?.setJointValues({...actual,...ghostTarget});status(error.message);$('plan-info').textContent=error.message;}if(cartesianGoal)throw error;}
 finally{busy=false;updateButtons();}
}
function drawTrail(){workspace.drawTrail(plan,ghost,actual);}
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
$('gripper-open').onclick=()=>makePlan('gripper-open');$('gripper-close').onclick=()=>makePlan('gripper-closed');
for(const id of ["x","y","z"])$(id).oninput=()=>{if(plan&&plan.source!=='jog')invalidate('下方坐标目标已变化，请重新规划。',true);};$("reset-view").onclick=resetView;$("axes").onchange=()=>axisHelpers.forEach(a=>a.visible=$("axes").checked);$("ghost").onchange=updateGhostVisibility;
setInterval(()=>{power.render();updateTcp(false);if(execution&&ros.connected)cancellation.retry(execution);if(lastState&&!fresh()){$("data-status").textContent="关节数据已超过 2.5 秒未更新";invalidate('关节反馈已过期，请重新同步和规划。');}if(plan&&!busy&&controlMode==='real'&&Date.now()-plan.createdAt>=30000)invalidate('规划已超过 30 秒，请重新规划。');updateButtons();},500);
function animate(now){
 requestAnimationFrame(animate);
 workspace.render({plan,ghost,actual,previewTime,now});
}
requestAnimationFrame(animate);updateButtons();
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
