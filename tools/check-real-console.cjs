// ROS transport double only. This test cannot connect to physical hardware.
const assert=require('node:assert/strict');
const fs=require('node:fs');
const {chromium}=require('C:/Users/Administrator/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');

async function canvasPixels(page){
 return page.evaluate(()=>new Promise(resolve=>requestAnimationFrame(()=>{
  const canvas=document.querySelector('#canvas canvas'),gl=canvas.getContext('webgl2')||canvas.getContext('webgl');
  const pixels=new Uint8Array(canvas.width*canvas.height*4);
  gl.readPixels(0,0,canvas.width,canvas.height,gl.RGBA,gl.UNSIGNED_BYTE,pixels);
  const colors=new Set();let checksum=0;
  for(let i=0;i<pixels.length;i+=68){colors.add(`${pixels[i]},${pixels[i+1]},${pixels[i+2]}`);checksum=(checksum+pixels[i]*(i+1))%2147483647;}
  resolve({colors:colors.size,checksum});
 })));
}

async function assertGhostArm(page,arm,preview='ghost'){
 const links=await page.evaluate(preview=>{
  const visible=[];
  openarmDebug[preview].traverse(mesh=>{
   if(!mesh.isMesh||!mesh.visible)return;
   let link=mesh.parent;while(link&&!link.isURDFLink)link=link.parent;
   visible.push(link?.name??'');
  });
  return visible;
 },preview);
 assert.ok(links.length>0,'Selected arm must have visible ghost meshes');
 assert.ok(links.every(name=>name.startsWith(`openarm_${arm}_`)),`Only ${arm} ghost meshes should be visible`);
}

(async()=>{
 const mode=process.env.OPENARM_TEST_MODE||'real';
 const planService=mode==='real'?'/openarm_web/plan_kinematic_path':'/plan_kinematic_path';
 const modeLabel=arm=>mode==='real'?`实机 · ${arm==='left'?'左臂':'右臂'}`:'虚拟硬件';
 const browser=await chromium.launch({headless:true,channel:'chrome'});
 try{
  const page=await browser.newPage({viewport:{width:1440,height:1000}}),errors=[];
  page.on('pageerror',error=>errors.push(error.message));
  await page.addInitScript(({xml,mode})=>{
   const names=['left','right'].flatMap(arm=>Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`).concat(`openarm_${arm}_finger_joint1`));
   const state={ready:true,mode,session:'target-browser-test',generation:1,busy:false,owner:null,
    arms:{left:{state:'on'},right:{state:'on'}},features:{trajectory:{left:true,right:true},gripper:{left:true,right:true},power:false,home:true,cartesian_jog:'servo-twist-v1'},
    jog:{available:{left:false,right:false},phase:'stopped',diagnostic:'等待配套 Servo 节点',max_speed:.02,servo_status:0,
     collision_policy:'cap-50-v1',collision_slowdown_limit:.5,collision:{left:{fresh:true,effective_scale:1},right:{fresh:true,effective_scale:1}}}};
   window.realState=state;
   window.jointPositions=Object.fromEntries(names.map(n=>[n,0]));
   window.WebSocket=class{
    static OPEN=1;
    constructor(){this.readyState=1;window.sent=[];window.protocol=this;setTimeout(()=>this.onopen?.(),0);}
    emit(message){this.onmessage?.({data:JSON.stringify(message)});}
    reply(request,values){this.emit({op:'service_response',id:request.id,result:true,values});}
    publish(){this.emit({op:'publish',topic:'/openarm_web/status',msg:{data:JSON.stringify(state)}});}
    joints(){this.emit({op:'publish',topic:'/joint_states',msg:{name:names,position:names.map(n=>jointPositions[n]),velocity:names.map(()=>0),effort:names.map(()=>0)}});}
    send(raw){
     const data=JSON.parse(raw);sent.push(data);
     if(data.op==='subscribe'&&data.topic==='/joint_states')this.jointTimer=setInterval(()=>this.joints(),100);
     if(data.op==='subscribe'&&data.topic==='/openarm_web/status')this.statusTimer=setInterval(()=>this.publish(),100);
     if(data.op==='call_service'){
      const service=data.service;
      if(service==='/move_group/get_parameters'&&window.blockMoveIt)return;
      if(service==='/rosbridge_websocket/get_parameters')this.reply(data,{values:[{type:1,bool_value:true}]});
      else if(service==='/robot_state_publisher/get_parameters'){
       if(window.delayVerify)window.delayedVerify=()=>this.reply(data,{values:[{string_value:xml}]});
       else this.reply(data,{values:[{string_value:xml}]});
      }
      else if(service==='/controller_manager/list_hardware_components')this.reply(data,{component:['left','right'].map(arm=>({name:`openarm_${arm}_hardware_interface`,class_type:mode==='real'?'openarm_hardware/OpenArmHW':'mock_components/GenericSystem',state:state.arms[arm].state==='off'?{id:2,label:'inactive'}:{id:3,label:'active'}}))});
      else if(service==='/move_group/get_parameters')this.reply(data,{values:[{string_value:`<robot>${['left','right'].map(a=>`<group name="${a}_arm"/><group_state name="home" group="${a}_arm">${Array.from({length:7},(_,i)=>`<joint name="openarm_${a}_joint${i+1}" value="0"/>`).join('')}</group_state><group name="${a}_gripper"/><group_state name="open" group="${a}_gripper"><joint name="openarm_${a}_finger_joint1" value="0.044"/></group_state><group_state name="closed" group="${a}_gripper"><joint name="openarm_${a}_finger_joint1" value="0"/></group_state>`).join('')}</robot>`}]});
      else if(service==='/openarm_web/get_status')this.reply(data,{success:true,message:JSON.stringify(state)});
      else if(['/openarm_web/plan_kinematic_path','/plan_kinematic_path'].includes(service)){
       window.planningRequest=data;
       if(window.failNextPlan){window.failNextPlan=false;this.reply(data,{motion_plan_response:{error_code:{val:-31}}});return;}
       const group=data.args.motion_plan_request.group_name;
       const arm=group.startsWith('right_')?'right':'left';
       const joints=group.endsWith('_gripper')?[`openarm_${arm}_finger_joint1`]:names.filter(n=>n.startsWith(`openarm_${arm}_joint`));
       const constraints=data.args.motion_plan_request.goal_constraints[0].joint_constraints;
       const target=joints.map((n,i)=>constraints?.find(j=>j.joint_name===n)?.position??(jointPositions[n]+(i===0?.02:0)));
       const result={motion_plan_response:{error_code:{val:1},trajectory:{joint_trajectory:{joint_names:joints,points:[{positions:joints.map(n=>jointPositions[n]),time_from_start:{sec:0,nanosec:0}},{positions:target,time_from_start:{sec:2,nanosec:0}}]}}}};
       if(window.badNextPath){window.badNextPath=false;result.motion_plan_response.trajectory.joint_trajectory.points.splice(1,0,{positions:joints.map((n,i)=>jointPositions[n]-(i===0?1.5:0)),time_from_start:{sec:1,nanosec:0}});}
       if(window.delayPlanning)window.delayedPlan=()=>this.reply(data,result);else this.reply(data,result);
      }else if(service==='/compute_ik'){
       throw Error('Cartesian ghost must use local geometry without remote IK');
      }else if(['/openarm_web/left_jog_start','/openarm_web/right_jog_start'].includes(service)){
       const arm=service.includes('/left_')?'left':'right';
       const lease={token:'real-jog-'+Date.now(),arm,session:state.session,generation:state.generation};
       state.busy=true;state.owner='motion';state.jog={...state.jog,...lease,phase:'armed'};
       this.reply(data,{success:true,message:JSON.stringify(lease)});this.publish();
      }else if(service==='/openarm_web/jog_stop'){
       state.jog.phase='stopping';this.publish();this.reply(data,{success:true,message:'stopping'});
       setTimeout(()=>{state.jog.phase='stopped';state.busy=false;state.owner=null;this.publish();},250);
      }
     }
     if(data.op==='send_action_goal'){state.busy=true;state.owner='motion';window.currentAction=data;this.publish();}
     if(data.op==='cancel_action_goal')window.cancelSeen=true;
    }
    finish(success=false){
     const action=currentAction;
     if(success){const jt=action.args.trajectory.joint_trajectory;jt.joint_names.forEach((name,i)=>jointPositions[name]=jt.points.at(-1).positions[i]);if(window.sagWrist)jointPositions.openarm_left_joint6=.12;this.joints();}
     window.currentAction=null;window.cancelSeen=false;state.busy=false;state.owner=null;this.publish();
     this.emit({op:'action_result',id:action.id,result:true,status:success?4:5,values:{error_code:{val:success?1:-7}}});
    }
    close(){this.readyState=3;clearInterval(this.jointTimer);clearInterval(this.statusTimer);}
   };
  },{xml:fs.readFileSync('public/model/openarm.urdf','utf8'),mode});
  await page.goto(process.env.OPENARM_WEB_URL||'http://127.0.0.1:5173');
  await page.waitForLoadState('networkidle');await page.waitForFunction(()=>window.modelReady);
  await page.locator('#connect').click();
  await page.waitForFunction(()=>openarmDebug.verified&&!document.querySelector('#plan-joint').disabled);
  // The power lamp observes measured motion, including noise and feedback loss.
  await page.waitForFunction(()=>document.querySelector('#power-moving').dataset.state==='stopped');
  await page.evaluate(()=>{
   let step=0;
   window.motionTimer=setInterval(()=>{jointPositions.openarm_left_joint1=++step%2?.0006:-.0006;},90);
  });
  await page.waitForTimeout(1600);
  assert.equal(await page.locator('#power-moving').getAttribute('data-state'),'stopped','Bounded feedback noise must not look like continued motion');
  await page.evaluate(()=>{
   clearInterval(window.motionTimer);
   window.motionTimer=setInterval(()=>{jointPositions.openarm_left_joint1+=.001;},100);
  });
  await page.waitForFunction(()=>document.querySelector('#power-moving').dataset.state==='moving');
  await page.evaluate(()=>{clearInterval(window.motionTimer);jointPositions.openarm_left_joint1=0;});
  await page.waitForFunction(()=>document.querySelector('#power-moving').dataset.state==='stopped');
  await page.evaluate(()=>clearInterval(protocol.jointTimer));
  await page.waitForFunction(()=>document.querySelector('#power-moving').dataset.state==='unknown');
  await page.evaluate(()=>{protocol.jointTimer=setInterval(()=>protocol.joints(),100);});
  await page.waitForFunction(()=>document.querySelector('#power-moving').dataset.state==='stopped');
  assert.equal(await page.evaluate(()=>sent.some(d=>d.op==='send_action_goal'||d.op==='publish')),false,'Motion observation must not issue movement commands');
  assert.equal(await page.locator('#hardware-mode').innerText(),modeLabel('left'));
  assert.equal(await page.locator('#speed,#speed-value,.speed').count(),0);
  assert.equal(await page.evaluate(()=>openarmDebug.planningSpeed),mode==='real'?.05:.15);
  // A small negative J4 reading near zero must not become an invalid goal.
  await page.locator('#arm-right').click();
  await page.evaluate(()=>{jointPositions.openarm_right_joint4=-.0005722133211261138;protocol.joints();});
  await page.locator('#sync').click();
  assert.equal(await page.evaluate(()=>openarmDebug.actual.openarm_right_joint4),-.0005722133211261138,'Preserve raw feedback');
  assert.equal(await page.locator('#openarm_right_joint4').evaluate(el=>el.parentElement.querySelector('.readout span').textContent),'0.0°','The synchronized goal must fit the real joint limit');
  await page.locator('#plan-joint').click();
  await page.waitForFunction(()=>!!openarmDebug.plan);
  assert.equal(await page.evaluate(()=>planningRequest.args.motion_plan_request.goal_constraints[0].joint_constraints.find(j=>j.joint_name==='openarm_right_joint4').position),0);
  assert.equal(await page.evaluate(()=>planningRequest.args.motion_plan_request.start_state.joint_state.position[planningRequest.args.motion_plan_request.start_state.joint_state.name.indexOf('openarm_right_joint4')]),-.0005722133211261138,'Never change the measured start state');
  assert.equal(await page.evaluate(()=>sent.some(d=>d.op==='send_action_goal')),false,'Planning must not execute');
  await page.evaluate(()=>{jointPositions.openarm_right_joint4=0;protocol.joints();});
  await page.locator('#sync').click();
  // Later checks start with a clean command history and the original arm.
  await page.evaluate(()=>{sent.length=0;});
  await page.locator('#arm-left').click();
  for(const id of ['power-on','power-off'])if(mode==='real')assert.equal(await page.locator('#'+id).isDisabled(),true,id);
  if(mode==='real')assert.ok((await page.locator('#power-description').textContent()).includes('一臂断电时只有该臂被禁止运动'),'Real mode must describe the per-arm interlock');
  assert.equal(await page.locator('#power-runbook').isVisible(),false,'Detailed workflow starts collapsed');
  await page.locator('#power-details-label').click();
  assert.equal(await page.locator('#power-runbook').isVisible(),true);
  await page.locator('#power-details-label').click();
  await page.evaluate(()=>new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(resolve))));
  if(mode==='real')await page.screenshot({path:'docs/screenshots/console-priority-numeric.png',fullPage:true});
  assert.equal(await page.locator('#power-boundary').isVisible(),mode==='real');
  if(mode==='real'){
   assert.match(await page.locator('#power-on-title').innerText(),/上电.*回零/);
   assert.match(await page.locator('#power-off-title').innerText(),/归零.*失能/);
   assert.match(await page.locator('#power-availability').innerText(),/未开放/);
  }
  // Both modes share one content area; switching replaces the visible controls.
  assert.equal(await page.evaluate(()=>openarmDebug.motionMode),'numeric','Numeric target entry is the default mode');
  assert.equal(await page.locator('#motion-mode-joint').getAttribute('aria-pressed'),'true');
  assert.equal(await page.locator('#motion-numeric').isVisible(),true);
  assert.equal(await page.locator('#motion-jog').isVisible(),false,'Only numeric controls are visible initially');
  assert.equal(await page.locator('#jog-focus').isDisabled(),true,'Jog pad cannot run while numeric targets own the module');
  assert.equal(await page.locator('#jog-plan').isDisabled(),true);
  await page.locator('#ros-motion').screenshot({path:'docs/screenshots/motion-panel-numeric.png'});
  await page.locator('#motion-mode-jog').click();
  await page.waitForFunction(()=>openarmDebug.motionMode==='jog'&&!document.querySelector('#jog-focus').disabled);
  assert.equal(await page.locator('#motion-numeric').isVisible(),false,'Jog controls replace numeric controls');
  assert.equal(await page.locator('#motion-jog').isVisible(),true);
  assert.equal(await page.locator('#plan-info').isVisible(),true,'Planning feedback stays visible in both modes');
  assert.equal(await page.locator('#plan-joint').isDisabled(),true,'Numeric planning is locked while jog owns the module');
  assert.equal(await page.locator('#x').isDisabled(),true);
  assert.equal(await page.locator('#jog-focus').isDisabled(),false,'Target planning does not require Servo');
  assert.equal(await page.locator('#return-home').isDisabled(),false);
  assert.match(await page.locator('#jog-phase').innerText(),/等待设置目标/);
  assert.deepEqual(await page.locator('[data-ros-rate]').evaluateAll(buttons=>buttons.map(b=>Number(b.dataset.rosRate))),[.01,.05]);
  assert.deepEqual(await page.locator('[data-ros-rate]').allTextContents(),['慢','快']);
  assert.equal(await page.locator('#jog-target-rate').innerText(),'慢');
  await page.locator('[data-ros-rate="0.05"]').click();
  assert.equal(await page.locator('#jog-target-rate').innerText(),'快');
  assert.equal(await page.evaluate(()=>openarmDebug.jog.session.speed),.05);
  await page.locator('[data-ros-rate="0.01"]').click();
  assert.equal(await page.evaluate(()=>openarmDebug.jog.session.speed),.01);
  assert.equal(await page.locator('#jog-target-rate').innerText(),'慢');
  assert.equal(await page.evaluate(()=>openarmDebug.draftGhost.visible),true,'Entering jog shows the default blue arm before the first adjustment');
  assert.equal(await page.evaluate(()=>openarmDebug.pathGhost.visible),false,'Only one blue arm is visible');
  assert.equal(await page.evaluate(()=>openarmDebug.jog.session.goal),null,'A visible default ghost must not create a movement goal');
  assert.equal(await page.locator('#jog-plan').isDisabled(),true);
  assert.equal(await page.evaluate(()=>Object.entries(openarmDebug.actual).every(([n,q])=>Math.abs(openarmDebug.draftGhost.joints[n].jointValue[0]-q)<1e-9)),true);
  await page.locator('#ghost').uncheck();
  assert.equal(await page.evaluate(()=>openarmDebug.draftGhost.visible),false);
  await page.locator('#ghost').check();
  assert.equal(await page.evaluate(()=>openarmDebug.draftGhost.visible),true);
  await assertGhostArm(page,'left','draftGhost');
  await page.evaluate(()=>{jointPositions.openarm_left_joint1=.05;protocol.joints();});
  await page.waitForFunction(()=>Math.abs(openarmDebug.draftGhost.joints.openarm_left_joint1.jointValue[0]-.05)<1e-9);
  assert.equal(await page.evaluate(()=>openarmDebug.jog.session.goal),null,'Resting preview follows feedback without creating a draft');
  await page.evaluate(()=>{jointPositions.openarm_left_joint1=0;protocol.joints();});
  await page.locator('#arm-right').click();
  await assertGhostArm(page,'right','draftGhost');
  await page.locator('#arm-left').click();
  await assertGhostArm(page,'left','draftGhost');
  if(mode==='real')await page.screenshot({path:'docs/screenshots/console-priority-jog.png',fullPage:true});
  await page.locator('#ros-motion').screenshot({path:'docs/screenshots/motion-panel-jog.png'});
  await page.locator('#motion-mode-joint').click();
  await page.waitForFunction(()=>openarmDebug.motionMode==='numeric'&&!document.querySelector('#plan-joint').disabled);
  assert.equal(await page.locator('#motion-numeric').isVisible(),true);
  assert.equal(await page.locator('#motion-jog').isVisible(),false,'Switching back removes the jog controls from view');
  assert.equal(await page.evaluate(()=>sent.some(d=>d.op==='send_action_goal'||d.op==='publish')),false);
  await page.locator('#arm-right').click();assert.equal(await page.locator('#plan-joint').isDisabled(),false);
  assert.equal(await page.locator('#hardware-mode').innerText(),modeLabel('right'));
  assert.equal(await page.locator('#arm-right').getAttribute('aria-pressed'),'true');
  assert.equal(await page.locator('#openarm_right_joint1').count(),1);
  assert.equal(await page.evaluate(()=>sent.some(d=>d.service?.endsWith('/plan_kinematic_path')||d.op==='send_action_goal')),false);
  // An old left-only adapter must not accidentally gain right-arm controls.
  if(mode==='real'){
  await page.evaluate(()=>{realState.features.trajectory.right=false;protocol.publish();});
  await page.waitForFunction(()=>document.querySelector('#plan-joint').disabled);
  assert.equal(await page.locator('#hardware-mode').innerText(),'实机 · 右臂（仅反馈）');
  await page.evaluate(()=>{realState.features.trajectory.right=true;protocol.publish();});
  await page.waitForFunction(()=>!document.querySelector('#plan-joint').disabled);
  }
  for(const [arm,kind] of [['left','joint'],['right','joint'],['right','xyz']]){
   await page.locator('#arm-'+arm).click();
   assert.equal(await page.locator('#hardware-mode').innerText(),modeLabel(arm));
   assert.equal(await page.evaluate(()=>openarmDebug.plan),null);
   const sentBefore=await page.evaluate(()=>sent.filter(d=>d.op==='send_action_goal').length);
   await page.locator('#plan-'+kind).click();await page.waitForFunction(()=>!!openarmDebug.plan);
   assert.equal(await page.evaluate(()=>planningRequest.args.motion_plan_request.group_name),arm+'_arm');
   assert.equal(await page.evaluate(()=>planningRequest.args.motion_plan_request.max_velocity_scaling_factor),mode==='real'?.05:.15);
   if(kind==='xyz')assert.equal(await page.evaluate(()=>planningRequest.args.motion_plan_request.goal_constraints[0].position_constraints[0].link_name),'openarm_right_hand_tcp');
   assert.equal(await page.evaluate(()=>sent.filter(d=>d.op==='send_action_goal').length),sentBefore);
   await page.locator('#execute').click();await page.waitForFunction(()=>!!window.currentAction);
   assert.equal(await page.evaluate(()=>currentAction.action),'/openarm_web/execute_trajectory');
   assert.deepEqual(await page.evaluate(()=>currentAction.args.trajectory.joint_trajectory.joint_names),Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`));
   assert.equal(await page.locator('#arm-left').isDisabled(),true);
   assert.equal(await page.locator('#arm-right').isDisabled(),true);
   assert.equal(await page.locator('#motion-mode-jog').isDisabled(),true,'Input mode cannot change while a trajectory is running');
   await page.locator('#cancel').click();await page.waitForFunction(()=>window.cancelSeen);
   assert.equal(await page.evaluate(()=>sent.some(d=>d.op==='publish'&&d.topic==='/trajectory_execution_event')),mode==='mock');
   await page.evaluate(()=>protocol.finish());await page.waitForFunction(()=>!openarmDebug.busy);
  }
  // Gripper plans reuse the approved adapter and execution button, never move
  // automatically, and contain only the selected finger (not wrist joints).
  for(const arm of ['left','right']){
   await page.locator('#arm-'+arm).click();
   for(const [button,expected] of [['gripper-open',.044],['gripper-close',0]]){
    const count=await page.evaluate(()=>sent.filter(d=>d.op==='send_action_goal').length);
    await page.locator('#'+button).click();await page.waitForFunction(()=>!!openarmDebug.plan);
    assert.equal(await page.evaluate(()=>planningRequest.args.motion_plan_request.group_name),arm+'_gripper');
    assert.deepEqual(await page.evaluate(()=>openarmDebug.plan.trajectory.joint_trajectory.joint_names),[`openarm_${arm}_finger_joint1`]);
    assert.deepEqual(await page.evaluate(()=>openarmDebug.plan.trajectory.joint_trajectory.points.at(-1).positions),[expected]);
    assert.equal(await page.evaluate(()=>sent.filter(d=>d.op==='send_action_goal').length),count);
    await page.locator('#execute').click();await page.waitForFunction(()=>!!window.currentAction);
    assert.equal(await page.locator('#gripper-open').isDisabled(),true);
    await page.evaluate(()=>protocol.finish(true));await page.waitForFunction(()=>!openarmDebug.busy);
   }
  }
  await page.evaluate(()=>{realState.features.gripper.right=false;protocol.publish();});
  assert.equal(await page.locator('#gripper-open').isDisabled(),true);
  await page.evaluate(()=>{realState.features.gripper.right=true;protocol.publish();});
  await page.locator('#motion-mode-jog').click();
  await page.locator('#gripper-open').click();await page.waitForFunction(()=>!!openarmDebug.plan);
  await page.locator('#motion-mode-joint').click();
  assert.equal(await page.evaluate(()=>openarmDebug.plan),null,'Mode changes invalidate gripper plans too');

  // Action success with sagging J6 must fail the bilateral restore without
  // moving the right arm or accepting the sag as a new home target.
  await page.locator('#arm-left').click();await page.locator('#sync').click();
  await page.locator('#openarm_left_joint1').evaluate(el=>{el.value='.2';el.dispatchEvent(new Event('input',{bubbles:true}));});
  await page.locator('#plan-joint').click();await page.waitForFunction(()=>!!openarmDebug.plan);
  await page.evaluate(()=>{window.sagWrist=true;});
  await page.locator('#execute').click();await page.waitForFunction(()=>!!window.currentAction);
  await page.evaluate(()=>protocol.finish(true));await page.waitForFunction(()=>!openarmDebug.busy);
  assert.equal(await page.locator('#openarm_left_joint6').evaluate(el=>el.parentElement.querySelector('.readout > span').textContent),'0.0°','Execution must preserve commanded J6 rather than saving sag as the target');
  assert.equal(await page.evaluate(()=>openarmDebug.actual.openarm_left_joint6),.12);
  await page.locator('#arm-right').click();
  await page.evaluate(()=>{jointPositions.openarm_left_joint1=.2;jointPositions.openarm_right_joint1=-.2;window.sagWrist=true;protocol.joints();});
  const beforeSag=await page.evaluate(()=>sent.filter(d=>d.op==='send_action_goal').length);
  await page.locator('#return-home').click();await page.locator('#home-confirm-start').click();
  await page.waitForFunction(()=>!!window.currentAction);
  await page.evaluate(()=>protocol.finish(true));
  await page.waitForFunction(()=>document.querySelector('#home-phase').textContent==='归位未完成');
  assert.equal(await page.evaluate(()=>sent.filter(d=>d.op==='send_action_goal').length),beforeSag+1);
  assert.match(await page.locator('#log').textContent(),/openarm_left_joint6.*6\.88/);
  await page.evaluate(()=>{window.sagWrist=false;jointPositions.openarm_left_finger_joint1=.044;jointPositions.openarm_right_finger_joint1=.044;protocol.joints();});
  await page.locator('#return-home').click();await page.locator('#home-confirm-start').click();
  for(const arm of ['left','right']){
   await page.waitForFunction(arm=>window.currentAction?.id.startsWith('home-')&&currentAction.args.trajectory.joint_trajectory.joint_names[0].startsWith(`openarm_${arm}_`),arm);
   assert.equal(await page.evaluate(()=>planningRequest.service),planService);
   assert.equal(await page.evaluate(()=>planningRequest.args.motion_plan_request.group_name),arm+'_arm');
   assert.equal(await page.locator('#arm-right').isDisabled(),true);
   await assertGhostArm(page,arm);
   await page.evaluate(()=>protocol.finish(true));
   await page.waitForFunction(arm=>window.currentAction?.args.trajectory.joint_trajectory.joint_names[0]===`openarm_${arm}_finger_joint1`,arm);
   assert.equal(await page.evaluate(()=>planningRequest.args.motion_plan_request.group_name),arm+'_gripper');
   assert.deepEqual(await page.evaluate(()=>currentAction.args.trajectory.joint_trajectory.joint_names),[`openarm_${arm}_finger_joint1`]);
   assert.deepEqual(await page.evaluate(()=>currentAction.args.trajectory.joint_trajectory.points.at(-1).positions),[0]);
   await page.evaluate(()=>protocol.finish(true));
  }
  await page.waitForFunction(()=>document.querySelector('#home-phase').textContent==='双臂已回到启动姿态');
  await assertGhostArm(page,'right');
  await page.evaluate(()=>{jointPositions.openarm_left_joint1=.2;jointPositions.openarm_right_joint1=-.2;protocol.joints();});
  const beforeCancel=await page.evaluate(()=>sent.filter(d=>d.op==='send_action_goal').length);
  await page.locator('#return-home').click();await page.locator('#home-confirm-start').click();
  await page.waitForFunction(()=>!!window.currentAction);
  await page.locator('#home-stop').click();await page.waitForFunction(()=>window.cancelSeen);
  await page.evaluate(()=>protocol.finish());
  await page.waitForFunction(()=>document.querySelector('#home-stop').hidden);
  await assertGhostArm(page,'right');
  assert.equal(await page.evaluate(()=>sent.filter(d=>d.op==='send_action_goal').length),beforeCancel+1);
  assert.equal(await page.evaluate(()=>sent.some(d=>d.op==='publish'&&d.topic==='/trajectory_execution_event')),mode==='mock');

  // One arm can remain off across reconnects while the other returns home.
  if(mode==='real'){
   for(const arm of ['left','right']){
    const other=arm==='left'?'right':'left';
    await page.evaluate(({arm,other})=>{realState.arms[arm].state='on';realState.arms[other].state='off';jointPositions[`openarm_${arm}_joint1`]=.2;jointPositions[`openarm_${arm}_finger_joint1`]=.044;jointPositions[`openarm_${other}_joint1`]=-.2;protocol.joints();protocol.publish();},{arm,other});
    await page.locator('#arm-'+other).click();
    await page.locator('#connect').click();await page.locator('#connect').click();
    await page.waitForFunction(()=>openarmDebug.verified);
    await page.waitForFunction(arm=>!document.querySelector(`#return-home-${arm}`).disabled,arm);
    assert.equal(await page.locator('#return-home').isDisabled(),true);
    assert.equal(await page.locator(`#return-home-${other}`).isDisabled(),true);
    assert.equal(await page.locator('#plan-joint').isDisabled(),true);
    const untouched=await page.evaluate(other=>Object.fromEntries(Object.entries(jointPositions).filter(([n])=>n.startsWith(`openarm_${other}_`))),other);
    const count=await page.evaluate(()=>sent.filter(d=>d.op==='send_action_goal').length);
    await page.locator(`#return-home-${arm}`).click();
    assert.match(await page.locator('#home-confirm-title').textContent(),new RegExp(arm==='left'?'左臂':'右臂'));
    assert.match(await page.locator('#home-confirm-description').textContent(),/碰撞检查不可靠/);
    await page.locator('#home-confirm-start').click();
    await page.waitForFunction(()=>!!window.currentAction);
    assert.ok((await page.evaluate(()=>currentAction.args.trajectory.joint_trajectory.joint_names)).every(name=>name.startsWith(`openarm_${arm}_joint`)));
    await page.evaluate(()=>protocol.finish(true));
    await page.waitForFunction(arm=>window.currentAction?.args.trajectory.joint_trajectory.joint_names[0]===`openarm_${arm}_finger_joint1`,arm);
    await page.evaluate(()=>protocol.finish(true));
    await page.waitForFunction(arm=>document.querySelector('#home-phase').textContent===`${arm==='left'?'左臂':'右臂'}已回到启动姿态`,arm);
    assert.equal(await page.evaluate(()=>sent.filter(d=>d.op==='send_action_goal').length),count+2);
    assert.deepEqual(await page.evaluate(other=>Object.fromEntries(Object.entries(jointPositions).filter(([n])=>n.startsWith(`openarm_${other}_`))),other),untouched);
    await page.locator('#arm-'+arm).click();assert.equal(await page.locator('#plan-joint').isDisabled(),false);
   }
   // History cache restore reconnects read-only; no power or motion request is replayed.
   await page.evaluate(()=>{window.dispatchEvent(new PageTransitionEvent('pagehide',{persisted:true}));});
   await page.evaluate(()=>{window.dispatchEvent(new PageTransitionEvent('pageshow',{persisted:true}));});
   await page.waitForFunction(()=>openarmDebug.verified&&!document.querySelector('#return-home-right').disabled);
   assert.equal(await page.evaluate(()=>sent.some(d=>d.op==='send_action_goal'||/_enable$|_disable$/.test(d.service??''))),false);
   await page.locator('#plan-joint').click();await page.waitForFunction(()=>!!openarmDebug.plan);
   await page.locator('#execute').click();await page.waitForFunction(()=>!!window.currentAction);
   await page.evaluate(()=>{window.dispatchEvent(new PageTransitionEvent('pagehide',{persisted:true}));window.dispatchEvent(new PageTransitionEvent('pageshow',{persisted:true}));});
   await page.waitForFunction(()=>openarmDebug.verified);
   assert.equal(await page.evaluate(()=>openarmDebug.busy),false,'Restored page must discard its local execution handle');
   assert.equal(await page.locator('#plan-joint').isDisabled(),true,'ROS still owns the unfinished motion');
   assert.equal(await page.evaluate(()=>sent.some(d=>d.op==='send_action_goal'||/_enable$|_disable$/.test(d.service??''))),false);
   await page.evaluate(()=>protocol.finish(true));
   await page.waitForFunction(()=>!document.querySelector('#return-home-right').disabled);
   await page.evaluate(()=>{realState.arms.left.state='on';realState.arms.right.state='on';protocol.publish();});
   await page.waitForFunction(()=>!document.querySelector('#return-home').disabled);
  }

  const plans=()=>page.evaluate(service=>sent.filter(d=>d.service===service).length,planService);
  const actions=()=>page.evaluate(()=>sent.filter(d=>d.op==='send_action_goal').length);
  const ghostValues=()=>page.evaluate(()=>Object.fromEntries(Object.entries(openarmDebug.draftGhost.joints).filter(([n])=>n.match(/_joint[1-7]$/)).map(([n,j])=>[n,j.jointValue[0]])));
  const numeric=()=>Promise.all(['x','y','z'].map(id=>page.locator('#'+id).inputValue()));
  async function setMode(mode,ready){
  if(await page.evaluate(()=>openarmDebug.motionMode)!==mode){await page.locator(mode==='numeric'?'#motion-mode-joint':'#motion-mode-jog').click();await page.waitForFunction(m=>openarmDebug.motionMode===m,mode);}
  if(ready)await page.waitForFunction(ready);
  }
  const numericMode=()=>setMode('numeric',()=>!document.querySelector('#plan-joint').disabled);
  const jogMode=()=>setMode('jog',()=>!document.querySelector('#jog-focus').disabled);
  async function draft(key='ArrowRight'){
  await jogMode();
   const count=await plans();
   await page.locator(`[data-ros-jog="${key}"]`).click();
   await page.waitForFunction(()=>openarmDebug.jog.session.phase==='draft');
   assert.equal(await plans(),count,'Click and release must never request a path');
  }
  async function planGhost(){
   await page.locator('#jog-plan').click();
   await page.waitForFunction(()=>openarmDebug.jog.session.phase==='planned');
   assert.equal(await page.locator('#execute').isDisabled(),false,'The single execute button runs whichever plan exists');
   assert.equal(await page.evaluate(()=>openarmDebug.plan.source),'jog');
  }

  // Numeric editing is live in numeric mode and never transmits motion; the jog half stays locked.
  await numericMode();
  await page.locator('#sync').click();
  await page.locator('#x').fill('0.4');
  assert.equal(await page.evaluate(()=>openarmDebug.jog.session.goal),null);
  await page.evaluate(()=>{for(const n of Object.keys(jointPositions))jointPositions[n]=0;protocol.joints();});
  for(const arm of ['left','right'])for(const key of ['ArrowRight','PageUp']){
   await page.locator('#arm-'+arm).click();
   const inputs=await numeric(),count=await actions();
   await jogMode();
   await draft(key);
   const preview=await page.evaluate(arm=>{
    openarmDebug.draftGhost.updateMatrixWorld(true);
    const m=openarmDebug.draftGhost.links[`openarm_${arm}_hand_tcp`].matrixWorld.elements;
    return {visible:openarmDebug.draftGhost.visible&&!openarmDebug.ghost.visible,delta:Math.max(...Array.from({length:7},(_,i)=>Math.abs(openarmDebug.draftGhost.joints[`openarm_${arm}_joint${i+1}`].jointValue[0]))),
     error:Math.hypot(...openarmDebug.jog.session.goal.position.map((v,i)=>v-m[12+i])),
     unchanged:Object.entries(openarmDebug.actual).every(([n,q])=>Math.abs(openarmDebug.robot.joints[n].jointValue[0]-q)<1e-9)};
   },arm);
   assert.ok(preview.delta>.001);assert.ok(preview.error<.0005);assert.equal(preview.unchanged,true);
   assert.equal(preview.visible,true,'Jog mode shows exactly one preview');
   assert.deepEqual(await numeric(),inputs,'Locked numeric controls keep their values across a jog draft');
   assert.equal(await actions(),count);
   await page.locator('#jog-reset').click();
   await setMode('numeric',()=>!document.querySelector('#x').disabled);
  }

  await numericMode();
  await page.evaluate(initial=>{Object.assign(jointPositions,initial);protocol.joints();},JSON.parse(fs.readFileSync('tools/fixtures/preview-fixtures.json','utf8')).initial);
  await page.locator('#sync').click();
  for(const arm of ['left','right']){
  await page.locator('#arm-'+arm).click();
  await jogMode();
  await page.locator('[data-ros-rate="0.05"]').click();
   for(const [key,axis,sign] of [['ArrowRight',0,1],['ArrowLeft',0,-1],['ArrowUp',1,1],['ArrowDown',1,-1],['PageUp',2,1],['PageDown',2,-1]]){
    await page.locator('#jog-reset').click({force:true});
    const count=await plans(),actionCount=await actions(),inputs=await numeric();
    await page.locator('#jog-focus').click();await page.keyboard.down(key);
    await page.waitForFunction(({axis,sign})=>{
     const s=openarmDebug.jog.session;return s.goal&&(s.goal.position[axis]-s.anchor.position[axis])*sign>=.005;
    },{axis,sign});
    const preview=await page.evaluate(arm=>{
     openarmDebug.draftGhost.updateMatrixWorld(true);
     const m=openarmDebug.draftGhost.links[`openarm_${arm}_hand_tcp`].matrixWorld.elements;
     return {visible:openarmDebug.draftGhost.visible,error:Math.hypot(...openarmDebug.jog.session.goal.position.map((v,i)=>v-m[12+i])),
      unchanged:Object.entries(openarmDebug.actual).every(([n,q])=>Math.abs(openarmDebug.robot.joints[n].jointValue[0]-q)<1e-9)};
    },arm);
    assert.equal(preview.visible,true);assert.equal(preview.unchanged,true);assert.ok(preview.error<.0005);
    assert.equal(await page.locator('#jog-plan').isDisabled(),true);
    await page.keyboard.up(key);
    await page.waitForFunction(()=>openarmDebug.jog.session.phase==='draft');
    const solved=await ghostValues();
    assert.equal(await plans(),count);assert.equal(await actions(),actionCount);
    assert.deepEqual(await numeric(),inputs);
    await planGhost();
    const request=await page.evaluate(()=>planningRequest.args.motion_plan_request);
    assert.equal(request.group_name,arm+'_arm');
    assert.equal(request.path_constraints.joint_constraints.length,7);
    assert.equal(request.path_constraints.orientation_constraints?.length??0,0);
    assert.equal(request.goal_constraints[0].position_constraints?.length??0,0,'No second pose IK request');
    for(const joint of request.goal_constraints[0].joint_constraints)assert.ok(Math.abs(joint.position-solved[joint.joint_name])<1e-9,'Plan exactly the displayed solved joints');
    assert.equal(await plans(),count+1);assert.equal(await actions(),actionCount);
    assert.deepEqual(await ghostValues(),solved,'Planned upper ghost remains at the selected endpoint');
   }
  await page.locator('#execute').click();await page.waitForFunction(()=>!!window.currentAction);
   assert.equal(await page.locator('#motion-mode-joint').isDisabled(),true,'Input mode stays locked while a trajectory runs');
   assert.ok(await page.evaluate(arm=>currentAction.args.trajectory.joint_trajectory.joint_names.every(n=>n.startsWith(`openarm_${arm}_`)),arm));
   await page.locator('#cancel').click();await page.waitForFunction(()=>window.cancelSeen);
   await page.evaluate(()=>protocol.finish());await page.waitForFunction(()=>!openarmDebug.busy);
  }

  // A failed plan preserves the full ghost and draft; the locked numeric half cannot disturb it.
  await draft();const beforeFailure=await ghostValues(),goal=await page.evaluate(()=>openarmDebug.jog.session.goal);
  await page.evaluate(()=>window.failNextPlan=true);await page.locator('#jog-plan').click();
  await page.waitForFunction(()=>openarmDebug.jog.session.phase==='error');
  assert.deepEqual(await ghostValues(),beforeFailure);assert.deepEqual(await page.evaluate(()=>openarmDebug.jog.session.goal),goal);
  assert.equal(await page.locator('#execute').isDisabled(),true);
  assert.equal(await page.locator('#x').isDisabled(),true,'Numeric coordinates are locked while jog owns the module');
  await page.locator('#jog-reset').click();
  assert.equal(await page.evaluate(()=>!!openarmDebug.jog.session.goal),false,'Reset clears the jog draft');
  const plansBefore=await plans();
  await page.locator('[data-ros-jog="ArrowRight"]').click();
  await page.waitForFunction(()=>openarmDebug.jog.session.phase==='draft'&&!!openarmDebug.jog.session.goal);
  const rebuilt=await ghostValues(),measured=await page.evaluate(()=>openarmDebug.actual);
  assert.ok(Object.keys(rebuilt).length>=14,'Reset plus one pad click rebuilds a full draft ghost');
  assert.ok(Object.keys(rebuilt).every(n=>Number.isFinite(rebuilt[n])));
  assert.ok(Object.keys(rebuilt).some(n=>Math.abs(rebuilt[n]-measured[n])>1e-6),'The rebuilt ghost previews a target instead of the measured pose');
  assert.equal(await plans(),plansBefore,'Click and release never requests a path');
  assert.equal(await page.evaluate(()=>openarmDebug.plan),null);
  assert.equal(await page.locator('#execute').isDisabled(),true);
  await setMode('numeric',()=>!document.querySelector('#x').disabled);
  assert.equal(await page.evaluate(()=>openarmDebug.jog.session.goal),null,'Switching input mode discards the jog draft');
  assert.equal(await page.evaluate(()=>openarmDebug.plan),null);
  assert.equal(await page.locator('#execute').isDisabled(),true);
  // Numeric editing starts from the measured pose: the discarded jog draft never comes back.
  await page.locator('#x').fill('0.35');
  assert.equal(await page.evaluate(()=>openarmDebug.jog.session.goal),null);
  // Numeric planning uses its own absolute pose; the jog draft was discarded by the mode switch.
  await page.locator('#x').fill('0.35');
  await page.locator('#plan-xyz').click();
  await page.waitForFunction(()=>openarmDebug.plan?.source==='xyz');
  assert.equal(await page.evaluate(()=>planningRequest.args.motion_plan_request.goal_constraints[0].position_constraints[0].constraint_region.primitive_poses[0].position.x),.35);
  assert.equal(await page.locator('#execute').isDisabled(),false);
  assert.equal(await page.evaluate(()=>openarmDebug.jog.session.goal),null,'Numeric mode has no jog draft to leak into the plan');
  await page.waitForTimeout(150);
  assert.equal(await page.evaluate(()=>openarmDebug.pathGhost.visible),true,'Numeric path owns the single preview');
  assert.equal(await page.evaluate(()=>openarmDebug.draftGhost.visible),false);
  await page.locator('#x').fill('0.351');
  assert.equal(await page.evaluate(()=>openarmDebug.plan),null,'Editing numeric coordinates invalidates the numeric path');
  assert.equal(await page.locator('#execute').isDisabled(),true);
  await page.locator('#x').fill('0.35');
  await page.locator('#plan-xyz').click();
  await page.waitForFunction(()=>openarmDebug.plan?.source==='xyz');


  // A rejected IK edit cannot move the point beyond the last solved ghost; reversing works.
  await draft();
  const beforeBoundary=await page.evaluate(()=>({goal:structuredClone(openarmDebug.jog.session.goal),values:{...openarmDebug.jog.session.values}}));
  assert.equal(await page.evaluate(()=>{
   const s=openarmDebug.jog.session;s.phase='editing';
   return s.accept({...s.goal,position:s.goal.position.map(v=>v+10)});
  }),false);
  assert.deepEqual(await page.evaluate(()=>({goal:openarmDebug.jog.session.goal,values:openarmDebug.jog.session.values})),beforeBoundary);
  await draft('ArrowLeft');
  assert.ok((await page.evaluate(()=>openarmDebug.jog.session.goal.position[0]))<beforeBoundary.goal.position[0]);

  // Delayed planning reset never restores a canceled ghost or path.
  await page.locator('#jog-reset').click();await draft();
  await page.screenshot({path:'docs/screenshots/single-click-before-planning.png',fullPage:true});
  await page.evaluate(()=>{window.delayPlanning=true;window.delayedPlan=null;});
  await page.locator('#jog-plan').click();await page.waitForFunction(()=>!!window.delayedPlan);
  await page.locator('#jog-reset').click();
  await page.evaluate(()=>{window.delayPlanning=false;window.delayedPlan();});
  await page.waitForFunction(()=>!openarmDebug.busy);
  assert.equal(await page.evaluate(()=>openarmDebug.plan),null);assert.equal(await page.evaluate(()=>openarmDebug.jog.session.goal),null);
  assert.ok(await page.evaluate(()=>Object.entries(openarmDebug.actual).every(([n,q])=>Math.abs(openarmDebug.pathGhost.joints[n].jointValue[0]-q)<1e-9)));
  // Invalid path detours are still rejected.
  await draft();await page.evaluate(()=>window.badNextPath=true);await page.locator('#jog-plan').click();
  await page.waitForFunction(()=>openarmDebug.jog.session.phase==='error');
  assert.equal(await page.evaluate(()=>openarmDebug.plan),null);assert.equal(await page.locator('#execute').isDisabled(),true);
  // Expired feedback revokes execution; recovery never resumes motion.
  await page.locator('#jog-reset').click();await draft('PageUp');await planGhost();
  await page.evaluate(()=>clearInterval(protocol.jointTimer));
  await page.waitForFunction(()=>openarmDebug.plan===null,null,{timeout:8000});
  assert.equal(await page.locator('#execute').isDisabled(),true);
  await page.evaluate(()=>{protocol.joints();protocol.jointTimer=setInterval(()=>protocol.joints(),100);});
  await page.waitForFunction(()=>!document.querySelector('#jog-focus').disabled);
  // Reset during execution verification revokes permission before any action is sent.
  await draft('PageUp');await planGhost();const beforeReset=await actions();
  await page.evaluate(()=>{window.delayVerify=true;window.delayedVerify=null;});
  await page.locator('#execute').click();await page.waitForFunction(()=>!!window.delayedVerify);
  await page.locator('#jog-reset').click();
  await page.evaluate(()=>{window.delayVerify=false;window.delayedVerify();});
  await page.waitForFunction(()=>!openarmDebug.busy);assert.equal(await actions(),beforeReset);

  // Pointer hold, cumulative clicks, and mobile preview remain usable.
  await page.evaluate(initial=>{Object.assign(jointPositions,initial);protocol.joints();},JSON.parse(fs.readFileSync('tools/fixtures/preview-fixtures.json','utf8')).initial);
  await numericMode();await page.locator('#sync').click();
  await jogMode();await page.locator('[data-ros-rate="0.01"]').click();
  const button=page.locator('[data-ros-jog="ArrowRight"]');await button.scrollIntoViewIfNeeded();
  const rect=await button.boundingBox();await page.mouse.move(rect.x+rect.width/2,rect.y+rect.height/2);await page.mouse.down();
  await page.waitForFunction(()=>openarmDebug.jog.session.goal&&openarmDebug.jog.session.goal.position[0]-openarmDebug.jog.session.anchor.position[0]>=.005);
  await page.mouse.up();await page.waitForFunction(()=>openarmDebug.jog.session.phase==='draft');
  const firstX=await page.evaluate(()=>openarmDebug.jog.session.goal.position[0]);await draft();
  assert.ok((await page.evaluate(()=>openarmDebug.jog.session.goal.position[0]))>firstX);
  await page.screenshot({path:`docs/screenshots/${mode==='real'?'real-console':'ros-jog'}-held-ghost.png`,fullPage:true});
  await planGhost();const pixels=await canvasPixels(page);assert.ok(pixels.colors>20);
  const canvasLocator=page.locator('#canvas canvas');await canvasLocator.scrollIntoViewIfNeeded();
  const canvas=await canvasLocator.boundingBox();
  await page.mouse.move(canvas.x+canvas.width/2,canvas.y+canvas.height/2);await page.mouse.down();
  await page.mouse.move(canvas.x+canvas.width/2+45,canvas.y+canvas.height/2+20,{steps:8});await page.mouse.up();
  assert.notEqual((await canvasPixels(page)).checksum,pixels.checksum);
  await page.screenshot({path:`docs/screenshots/${mode==='real'?'real-console':'ros-jog'}-desktop.png`,fullPage:true});
  await page.setViewportSize({width:390,height:844});
  assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+2),true);
  assert.ok((await canvasPixels(page)).colors>20);
  await page.screenshot({path:`docs/screenshots/${mode==='real'?'real-console':'ros-jog'}-mobile.png`,fullPage:true});
  await page.locator('#jog-reset').click();await page.locator('#jog-focus').click();await page.keyboard.down('ArrowRight');
  await page.waitForFunction(()=>openarmDebug.jog.session.goal.position[0]-openarmDebug.jog.session.anchor.position[0]>=.005);
  await page.screenshot({path:`docs/screenshots/${mode==='real'?'real-console':'ros-jog'}-mobile-held-ghost.png`,fullPage:true});
  await page.keyboard.press('Escape');await page.keyboard.up('ArrowRight');
  if(mode==='real'){
   await setMode('numeric');
   await page.setViewportSize({width:1440,height:1000});
   await page.evaluate(()=>{realState.features.power=true;protocol.publish();});
   await page.waitForFunction(()=>!document.querySelector('#power-off').disabled);
   await page.locator('.power-module').screenshot({path:'docs/screenshots/power-controls.png'});
   const beforeConfirmation=await page.evaluate(()=>sent.filter(d=>/_(enable|disable)$/.test(d.service??'')).length);
   await page.locator('#power-off').click();
   assert.match(await page.locator('#power-confirm-title').innerText(),/归零后失能/);
   assert.equal(await page.locator('#power-confirm').getAttribute('data-action'),'off');
   assert.match(await page.locator('#power-confirm-text').innerText(),/失去保持力矩/);
   await page.setViewportSize({width:1024,height:600});
   await page.locator('#power-confirm-cancel').focus();
   await page.locator('#power-confirm-cancel').evaluate(el=>el.scrollIntoView({block:'end',behavior:'instant'}));
   assert.equal(await page.locator('#power-confirm-cancel').evaluate(el=>{const r=el.getBoundingClientRect();return el.contains(document.elementFromPoint(r.x+r.width/2,r.y+r.height/2));}),true,'Expanded confirmation must keep keyboard focus unobscured');
   assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1),true);
   await page.setViewportSize({width:1440,height:1000});
   await page.locator('.power-module').screenshot({path:'docs/screenshots/power-confirm.png'});
   await page.locator('#power-confirm-cancel').click();
   assert.equal(await page.evaluate(()=>sent.filter(d=>/_(enable|disable)$/.test(d.service??'')).length),beforeConfirmation);
   await page.setViewportSize({width:390,height:844});
   await page.locator('.power-module').screenshot({path:'docs/screenshots/power-controls-mobile.png'});
   const before=await page.evaluate(()=>sent.length);
   await page.evaluate(()=>{
    Object.assign(realState,{ready:true,state_fresh:true,busy:false,owner:null,latched_error:null,
     operation:{id:'homing-fault',arm:'right',target:'on',stage:'fault',error:'零位等待超时：官方驱动未在 8 秒内把该臂送到零位，结果待核实'},
     arms:{left:{state:'off'},right:{state:'on'}}});realState.features.power=true;protocol.publish();
   });
   await page.locator('#arm-right').click();
   await page.waitForFunction(()=>!document.querySelector('#power-off').disabled);
   assert.equal(await page.locator('#plan-joint').isDisabled(),false);
   assert.match(await page.locator('#power-phase').textContent(),/零位等待超时/);
   assert.equal(await page.locator('#power-feedback').getAttribute('data-state'),'warning');
   assert.doesNotMatch(await page.locator('#power-availability').innerText(),/故障已锁存/);
   await page.locator('#arm-left').click();
   assert.equal(await page.locator('#power-on').isDisabled(),false);
   assert.equal(await page.locator('#plan-joint').isDisabled(),true);
   await page.locator('#arm-right').click();
   await page.locator('.power-module').screenshot({path:'docs/screenshots/power-homing-fault.png'});
   await page.evaluate(()=>{
    Object.assign(realState,{ready:false,state_fresh:true,busy:true,owner:'homing-fault',
     latched_error:'右臂零位等待超时；结果待核实',
     operation:{id:'homing-fault',arm:'right',target:'on',stage:'fault'},
     arms:{left:{state:'off'},right:{state:'on'}}});protocol.publish();
   });
   await page.waitForFunction(()=>document.querySelector('#power-lamp-left').dataset.state==='off');
   assert.equal(await page.locator('#power-state-left').textContent(),'ROS 控制器未激活');
   assert.equal(await page.locator('#power-state-right').textContent(),'ROS 控制器已激活');
   for(const id of ['power-on','power-off','plan-joint','plan-xyz'])assert.equal(await page.locator('#'+id).isDisabled(),true);
   assert.match(await page.locator('#power-phase').textContent(),/零位等待超时/);
   assert.equal(await page.locator('#power-feedback').getAttribute('data-state'),'fault');
   assert.match(await page.locator('#power-availability').innerText(),/故障已锁存/);
   const originalFault=await page.evaluate(()=>realState.latched_error);
   for(const width of [1024,390]){
    await page.setViewportSize({width,height:768});
    await page.evaluate(()=>{realState.latched_error='反馈异常：请在 ROS 端核实机械臂实际状态、当前任务和控制器。'.repeat(8);protocol.publish();});
    assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1),true,'Long faults must wrap without horizontal overflow');
    assert.ok((await page.locator('#power-phase').innerText()).length>100,'Long fault must remain readable');
   }
   await page.evaluate(value=>{realState.latched_error=value;protocol.publish();},originalFault);
   assert.equal(await page.evaluate(start=>sent.slice(start).some(d=>d.op==='send_action_goal'||/_(enable|disable)$/.test(d.service??'')),before),false);
   await page.setViewportSize({width:1440,height:1000});
   await page.locator('.power-module').screenshot({path:'docs/screenshots/power-fault-observed.png'});
   await page.evaluate(()=>{realState.state_fresh=false;protocol.publish();});
   await page.waitForFunction(()=>document.querySelector('#power-lamp-right').dataset.state==='unknown');
  }
  await page.locator('#connect').click();
  assert.equal(await page.locator('#plan-joint').isDisabled(),true);assert.equal(await page.evaluate(()=>openarmDebug.jog.session.goal),null);
  assert.equal(await page.locator('#execute').isDisabled(),true);
  assert.equal(await page.evaluate(()=>sent.some(d=>d.service==='/compute_ik'||d.service?.endsWith('_jog_start')||d.service==='/openarm_web/jog_stop'||d.topic==='/openarm_web/jog_command')),false);
  // Coordinator observation survives a MoveGroup timeout, without authorizing controls.
  await page.evaluate(()=>{
   window.blockMoveIt=true;
   Object.assign(realState,{ready:true,state_fresh:true,busy:false,owner:null,latched_error:null,operation:null,
    arms:{left:{state:'off'},right:{state:'on'}}});
   realState.features.power=true;
  });
  await page.locator('#connect').click();
  await page.waitForFunction(()=>sent.some(d=>d.service==='/move_group/get_parameters')&&!!openarmDebug.power);
  for(const width of [1024,390]){
   await page.setViewportSize({width,height:844});
   await page.waitForFunction(()=>document.querySelector('#coordinator-status').textContent==='协调服务已连接');
   assert.equal(await page.locator('#coordinator-status').isVisible(),true);
   assert.equal(await page.evaluate(()=>openarmDebug.verified),false);
   for(const id of ['power-on','power-off','power-confirm-ok','plan-joint','plan-xyz','execute'])assert.equal(await page.locator('#'+id).isDisabled(),true);
   assert.match(await page.locator('#power-availability').innerText(),/运动核验未通过/);
   assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1),true);
  }
  await page.waitForFunction(()=>document.querySelector('#status').textContent.includes('服务响应超时：/move_group/get_parameters'),null,{timeout:15000});
  assert.equal(await page.locator('#coordinator-status').innerText(),'协调服务已连接');
  assert.equal(await page.locator('#motion-state').innerText(),'运动核验未通过');
  assert.equal(await page.evaluate(()=>sent.some(d=>d.op==='send_action_goal'||/_(enable|disable)$/.test(d.service??''))),false);
  await page.screenshot({path:`docs/screenshots/${mode}-movegroup-timeout.png`,fullPage:true});
  await page.locator('#connect').click();
  assert.deepEqual(errors,[]);
  console.log(`${mode.toUpperCase()}_CONSOLE_PASS: one motion module with numeric/jog controls replacing each other; only the selected mode is visible and editable; shared planning feedback and execute button; both arms six-axis local IK; no release planning; explicit exact-ghost joint planning and scoped execution; a mode switch discards the other plan; boundary/failure retention; stale/reset/late reply guards; home and responsive canvas. ROS transport double only; no hardware.`);
 }finally{await browser.close();}
})().catch(error=>{console.error(error);process.exit(1);});
