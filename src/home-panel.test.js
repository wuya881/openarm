import {test} from 'node:test';
import assert from 'node:assert/strict';
import {HomePanel} from './home-panel.js';

function panel(){
 const panel=Object.create(HomePanel.prototype);
 panel.targets={};panel.sequence={running:false};panel.ros={connected:true};
 panel.options={power:{state:{mode:'real',features:{home:true}},canMove:()=>true},
  isVerified:()=>true,isFresh:()=>true,isBusy:()=>false};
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
