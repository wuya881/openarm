import {test} from 'node:test';
import assert from 'node:assert/strict';
import {CartesianTarget} from './cartesian-target.js';

function fixture(){
 let clock=0;
 const context={ready:true,arm:'left',session:'s',generation:1,actual:{j1:0},
  pose:{position:[.4,.2,.3],orientation:{x:0,y:0,z:0,w:1}}};
 const plans=[],updates=[];
 const target=new CartesianTarget({now:()=>clock,context:()=>context,
  plan:async goal=>{plans.push(goal);return {trajectory:{}};},
  preview:goal=>({values:{j1:goal.position[0]-.4,j2:goal.position[1]-.2,j3:goal.position[2]-.3}}),
  targetChanged:goal=>updates.push(goal),invalidate:()=>{},changed:()=>{}});
 return {target,context,plans,updates,advance:seconds=>{clock+=seconds;target.tick();}};
}

test('default target adjustment is 10 mm per second and never plans automatically',()=>{
 const {target,plans,advance}=fixture();
 target.press('mouse','ArrowRight');
 for(let i=0;i<10;i++)advance(.1);
 assert.ok(Math.abs(target.goal.position[0]-.41)<1e-10);
 assert.equal(plans.length,0);
});

test('holding and release edit only the ghost draft; explicit planning submits the solved joints',async()=>{
 const {target,plans,advance}=fixture();target.speed=.02;
 target.press('mouse','ArrowRight');
 for(let i=0;i<10;i++)advance(.1);
 assert.equal(plans.length,0);
 assert.ok(Math.abs(target.goal.position[0]-.42)<1e-10);
 await target.release('mouse');
 assert.equal(plans.length,0);assert.equal(target.phase,'draft');
 await target.requestPlan();
 assert.equal(plans.length,1);assert.equal(target.phase,'planned');
 assert.deepEqual(plans[0].orientation,{x:0,y:0,z:0,w:1});
 assert.ok(Math.abs(plans[0].values.j1-.02)<1e-10);
});

test('a short click creates a useful minimum draft displacement without planning',async()=>{
 const {target,plans}=fixture();target.press('mouse','PageDown');await target.release('mouse');
 assert.equal(plans.length,0);assert.ok(Math.abs(target.goal.position[2]-.298)<1e-10);
});

test('successive gestures accumulate at the virtual target and keep the anchored orientation',async()=>{
 const {target,context,plans}=fixture();
 target.press('x','ArrowRight');await target.release('x');
 context.pose.orientation={x:0,y:0,z:.001,w:1};
 target.press('y','ArrowUp');await target.release('y');
 assert.equal(plans.length,0);await target.requestPlan();
 assert.deepEqual(plans[0].position,[.402,.202,.3]);
 assert.deepEqual(plans[0].orientation,{x:0,y:0,z:0,w:1});
});

test('combined directions use a normalized velocity and cannot plan while an input is held',async()=>{
 const {target,plans,advance}=fixture();target.speed=.02;
 target.press('x','ArrowRight');target.press('y','ArrowUp');advance(.1);
 const delta=target.goal.position.map((v,i)=>v-[.4,.2,.3][i]);
 assert.ok(Math.abs(Math.hypot(...delta)-.002)<1e-10);
 await target.release('x');await target.requestPlan();assert.equal(plans.length,0);
 await target.release('y');assert.equal(plans.length,0);
 await target.requestPlan();assert.equal(plans.length,1);
});

test('blur or reset discards held input without requesting a path',async()=>{
 const {target,plans,advance}=fixture();target.press('mouse','ArrowRight');advance(.1);
 target.reset('blur');await target.release('mouse');advance(1);
 assert.equal(plans.length,0);assert.equal(target.goal,null);assert.equal(target.locked,false);
});

test('stale feedback, changed arm, session, generation or physical pose discard the draft',async()=>{
 for(const change of [c=>c.ready=false,c=>c.arm='right',c=>c.session='new',c=>c.generation++,c=>c.actual.j1=.1]){
  const {target,context,plans,advance}=fixture();target.press('mouse','ArrowRight');
  change(context);advance(.1);await target.release('mouse');
  assert.equal(plans.length,0);assert.equal(target.goal,null);
 }
});

test('a reset during planning ignores the late planning result',async()=>{
 const {target}=fixture();let resolve;
 target.plan=()=>new Promise(done=>resolve=done);
 target.press('mouse','ArrowRight');await target.release('mouse');const pending=target.requestPlan();
 assert.equal(target.phase,'planning');target.reset('cancelled');resolve({trajectory:{}});await pending;
 assert.equal(target.phase,'idle');assert.equal(target.goal,null);
});

test('a released draft is revoked when feedback or its anchored identity changes',async()=>{
 for(const change of [c=>c.ready=false,c=>c.arm='right',c=>c.session='new',c=>c.generation++,c=>c.actual.j1=.1]){
  const {target,context,advance}=fixture();target.press('x','ArrowRight');target.release('x');
  change(context);advance(.1);
  assert.equal(target.goal,null);assert.match(target.reason,/变化/);
 }
});

test('temporary UI busy state keeps a valid draft while preventing another plan',()=>{
 const {target,context,advance}=fixture();target.press('x','ArrowRight');target.release('x');
 context.valid=true;context.ready=false;advance(.1);
 assert.ok(target.goal);assert.equal(target.canPlan,false);
});

test('an unreachable goal leaves no executable preview and can be adjusted again',async()=>{
 const {target}=fixture();target.plan=async()=>{throw Error('unreachable');};
 target.press('mouse','ArrowRight');await target.release('mouse');await target.requestPlan();
 assert.equal(target.phase,'error');assert.equal(target.reason,'unreachable');
 target.press('mouse','ArrowLeft');assert.equal(target.phase,'editing');
});

test('unreachable edits cannot accumulate beyond the last accepted ghost and reversing remains usable',async()=>{
 const {target,plans}=fixture();
 const solve=target.preview;
 target.preview=goal=>goal.position[0]>.4021?false:solve(goal);
 target.press('x','ArrowRight');await target.release('x');
 const values={...target.values};
 for(let i=0;i<3;i++){target.press('x','ArrowRight');await target.release('x');}
 assert.equal(target.goal.position[0],.402);assert.deepEqual(target.values,values);
 await target.requestPlan();assert.equal(plans[0].position[0],.402);
 target.press('x','ArrowLeft');await target.release('x');
 assert.equal(target.goal.position[0],.4);
});

test('long holds are bounded and a suspended browser cannot jump the target on resume',()=>{
 const {target,advance}=fixture();target.speed=.05;target.press('mouse','ArrowRight');advance(60);
 assert.ok(target.goal.position[0]<=.405000001);
 for(let i=0;i<150;i++)advance(.1);
 assert.ok(target.goal.position[0]<=.700000001);
});
