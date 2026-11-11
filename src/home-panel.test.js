import {test} from 'node:test';
import assert from 'node:assert/strict';
import {HomePanel} from './home-panel.js';

function panel(){
 const panel=Object.create(HomePanel.prototype);
 panel.targets={openarm_left_finger_joint1:0,openarm_right_finger_joint1:0};panel.sequence={running:false};panel.ros={connected:true};
 panel.options={power:{state:{mode:'real',features:{home:true,gripper:{left:true,right:true}}},canMove:()=>true},
  isVerified:()=>true,isFresh:()=>true,isBusy:()=>false,getFeedback:()=>({positions:{openarm_left_finger_joint1:0,openarm_right_finger_joint1:0},received:{openarm_left_finger_joint1:Date.now(),openarm_right_finger_joint1:Date.now()}})};
 return panel;
}

test('real bilateral home requires explicit capability and both arms ready',()=>{
 const home=panel();assert.equal(home.canStart(),true);
 home.options.power.state.features.home=false;assert.equal(home.canStart(),false);
 home.options.power.state.features.home=true;home.options.power.canMove=arm=>arm==='left';
 assert.equal(home.canStart(),false);
});

test('real home plans through the same approved-plan adapter as manual goals',async()=>{
 const home=panel(),names=Array.from({length:7},(_,i)=>`openarm_right_joint${i+1}`);
 home.limits=Object.fromEntries(names.map(n=>[n,{lower:-2,upper:2}]));
 home.options.log=()=>{};home.options.onPreview=()=>{};
 let called;
 home.ros.call=async(service,request)=>{called={service,request};return {motion_plan_response:{error_code:{val:1},trajectory:{joint_trajectory:{points:[{}]}}}};};
 const targets=Object.fromEntries(names.map(n=>[n,0]));
 await home.plan('right',targets,{actual:targets,session:'s',generation:1});
 assert.equal(called.service,'/openarm_web/plan_kinematic_path');
 assert.equal(called.request.motion_plan_request.group_name,'right_arm');
 assert.equal(called.request.motion_plan_request.max_velocity_scaling_factor,.1);
 assert.ok(called.request.motion_plan_request.goal_constraints[0].joint_constraints.every(j=>j.joint_name.startsWith('openarm_right_joint')));
});

test('single-arm restore remains available when the other arm is off',async()=>{
 for(const arm of ['left','right']){
  const home=panel();home.options.power.canMove=side=>side===arm;
  home.options.power.refresh=async()=>{};home.options.getActual=()=>({});
  assert.equal(home.canStart([arm]),true);
  assert.equal(home.canStart(),false);
  const other=arm==='left'?'right':'left';
  assert.equal(home.canStart([other]),false);
  home.activeArms=[arm];assert.equal((await home.context()).ready,true);
 }
});

test('home arrival timeout identifies the bent wrist despite controller success',async t=>{
 const home=panel();let now=1000;
 t.mock.method(Date,'now',()=>now);
 t.mock.method(globalThis,'setTimeout',fn=>{now+=100;queueMicrotask(fn);});
 home.sequence.checked=async()=>({ready:true});
 const targets=Object.fromEntries(Array.from({length:7},(_,i)=>[`openarm_right_joint${i+1}`,0]));
 home.options.getFeedback=()=>({positions:{...targets,openarm_right_joint6:.12},received:Object.fromEntries(Object.keys(targets).map(n=>[n,now]))});
 await assert.rejects(home.confirmArrival('right',targets,{session:'s',generation:1}),/openarm_right_joint6.*6\.88/);
 assert.equal(now,9000);
});

test('home arrival accepts fresh stable actual angles without changing the finger target',async t=>{
 const home=panel();let now=1000;
 t.mock.method(Date,'now',()=>now);
 t.mock.method(globalThis,'setTimeout',fn=>{now+=100;queueMicrotask(fn);});
 home.sequence.checked=async()=>({ready:true});
 const targets=Object.fromEntries(Array.from({length:7},(_,i)=>[`openarm_right_joint${i+1}`,0]));
 home.options.getFeedback=()=>({positions:{...targets,openarm_right_finger_joint1:.04},received:Object.fromEntries(Object.keys(targets).map(n=>[n,now]))});
 await home.confirmArrival('right',targets,{session:'s',generation:1});
 assert.equal(now,2100);assert.equal(targets.openarm_right_finger_joint1,undefined);
});

test('wrist deviations between async status checks prevent a false continuous arrival',async t=>{
 const home=panel();let now=1000;
 const targets=Object.fromEntries(Array.from({length:7},(_,i)=>[`openarm_right_joint${i+1}`,0]));
 let data;
 const sample=value=>{data={positions:{...targets,openarm_right_joint6:value},received:Object.fromEntries(Object.keys(targets).map(n=>[n,now]))};home.handle({op:'publish',topic:'/joint_states'});};
 home.options.getFeedback=()=>data;home.sequence.checked=async()=>({ready:true});
 t.mock.method(Date,'now',()=>now);
 t.mock.method(globalThis,'setTimeout',fn=>{now+=50;sample(.12);now+=50;sample(0);queueMicrotask(fn);});
 sample(0);
 await assert.rejects(home.confirmArrival('right',targets,{session:'s',generation:1}),/归位未确认/);
});

test('restore is disabled for a selected gripper without capability or fresh feedback',()=>{
 const home=panel();home.options.power.state.features.gripper.right=false;
 assert.equal(home.canStart(['right']),false);assert.equal(home.canStart(['left']),true);
 home.options.power.state.features.gripper.right=true;
 home.options.getFeedback=()=>({positions:{openarm_right_finger_joint1:0},received:{openarm_right_finger_joint1:Date.now()-1000}});
 assert.equal(home.canStart(['right']),false);
});
test('restore gripper plans the selected closed target and waits for its arrival',async()=>{
 const home=panel(),events=[];
 home.sequence.checked=async()=>({actual:{openarm_right_finger_joint1:.02}});
 home.sequence.setPhase=phase=>events.push(phase);
 home.plan=async(arm,targets,context,gripper)=>{assert.equal(arm,'right');assert.equal(gripper,true);assert.equal(targets.openarm_right_finger_joint1,0);return {side:arm};};
 home.execute=async()=>events.push('execute');home.confirmArrival=async(arm,targets,baseline,gripper)=>{assert.equal(gripper,true);events.push('arrival');};
 await home.restoreGripper('right',home.targets,{session:'s',generation:1});
 assert.deepEqual(events,['planning-gripper-right','executing-gripper-right','execute','verifying-gripper-right','arrival']);
});

test('gripper home uses the single-finger planning group and refuses a wrong-arm response',async()=>{
 const home=panel(),name='openarm_right_finger_joint1';home.limits={[name]:{lower:0,upper:.044}};
 home.options.log=()=>{};home.options.onPreview=()=>{};let called;
 home.ros.call=async(service,request)=>{called=request;return {motion_plan_response:{error_code:{val:1},trajectory:{joint_trajectory:{joint_names:[name],points:[{positions:[0]},{positions:[.044]}]}}}};};
 await home.plan('right',{[name]:.044},{actual:{[name]:0}},true);
 assert.equal(called.motion_plan_request.group_name,'right_gripper');
 assert.equal(called.motion_plan_request.goal_constraints[0].joint_constraints[0].tolerance_above,.0001);
 home.ros.call=async()=>({motion_plan_response:{error_code:{val:1},trajectory:{joint_trajectory:{joint_names:['openarm_left_finger_joint1'],points:[{positions:[.044]}]}}}});
 await assert.rejects(home.plan('right',{[name]:.044},{actual:{[name]:0}},true),/夹爪复原规划无效/);
});
