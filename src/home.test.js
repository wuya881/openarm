import {test} from 'node:test';
import assert from 'node:assert/strict';
import {HomeSequence,homeTargets} from './home.js';

const names=arm=>Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`);
const limits=Object.fromEntries(['left','right'].flatMap(arm=>names(arm)).map(name=>[name,{lower:-2,upper:2}]));
for(const arm of ['left','right'])limits[`openarm_${arm}_finger_joint1`]={lower:0,upper:.044};
const states=['left','right'].map(arm=>({group:`${arm}_arm`,name:'home',joints:names(arm).map(name=>({name,value:'0'}))}));
const target=Object.fromEntries(Object.keys(limits).map(name=>[name,0]));
for(const arm of ['left','right']){
 target[`openarm_${arm}_finger_joint1`]=0;
 for(const [name,value] of [['open','.044'],['closed','0']])states.push({group:`${arm}_gripper`,name,joints:[{name:`openarm_${arm}_finger_joint1`,value}]});
}
function fixture(){
 const context={ready:true,session:'s',generation:1,actual:Object.fromEntries(Object.keys(limits).map(name=>[name,.3]))};
 const events=[];
 const home=new HomeSequence({getContext:async()=>context,plan:async arm=>{events.push(`plan-${arm}`);return arm;},execute:async arm=>{events.push(`execute-${arm}`);},confirm:async()=>{},restoreGripper:async()=>{},stop:()=>events.push('stop')});
 return {home,context,events};
}

test('official home requires complete, finite, in-limit targets for both arms',()=>{
 assert.deepEqual(homeTargets(states,limits),target);
 for(const mutate of [s=>s.pop(),s=>s[0].joints.pop(),s=>s[0].joints[0].value='NaN',s=>s[0].joints[0].value='',s=>s[0].joints[0].value='3',s=>s[0].joints[1].name=s[0].joints[0].name]){
  const changed=structuredClone(states);mutate(changed);
  assert.throws(()=>homeTargets(changed,limits));
 }
});
test('both arms return sequentially and the next arm waits for actual execution completion',async()=>{
 const {home,events}=fixture();let finish;
 home.execute=arm=>{events.push(`execute-${arm}`);return arm==='left'?new Promise(resolve=>finish=resolve):Promise.resolve();};
 const running=home.run(target);await new Promise(resolve=>setTimeout(resolve,0));
 assert.equal(home.running,true);assert.deepEqual(events,['plan-left','execute-left']);
 finish();await running;assert.deepEqual(events,['plan-left','execute-left','plan-right','execute-right']);assert.equal(home.running,false);
});
test('cancel while planning discards a late plan and never starts motion',async()=>{
 const {home,events}=fixture();let finish;
 home.plan=arm=>{events.push(`plan-${arm}`);return new Promise(resolve=>finish=resolve);};
 const running=home.run(target);await new Promise(resolve=>setTimeout(resolve,0));home.cancel();finish('left');
 await assert.rejects(running,/取消/);assert.deepEqual(events,['plan-left','stop']);
});
test('cancel during first-arm execution prevents second-arm motion',async()=>{
 const {home,events}=fixture();let finish;
 home.execute=arm=>{events.push(`execute-${arm}`);return new Promise(resolve=>finish=resolve);};
 const running=home.run(target);await new Promise(resolve=>setTimeout(resolve,0));home.cancel();finish();
 await assert.rejects(running,/取消/);assert.deepEqual(events,['plan-left','execute-left','stop']);
});
test('connection, power or coordinator generation change invalidates a planned return',async()=>{
 for(const change of [c=>c.ready=false,c=>c.session='other',c=>c.generation++]){
  const {home,context,events}=fixture();home.plan=async arm=>{events.push(`plan-${arm}`);change(context);return arm;};
  await assert.rejects(home.run(target));assert.deepEqual(events,['plan-left']);
 }
});
test('failed first-arm execution cannot advance to second arm or retry automatically',async()=>{
 const {home,events}=fixture();home.execute=async()=>{throw Error('execution failed');};
 await assert.rejects(home.run(target),/execution failed/);assert.deepEqual(events,['plan-left']);assert.equal(home.running,false);
});
test('already-home joints do not move and duplicate requests are rejected',async()=>{
 const {home,context,events}=fixture();context.actual={...target};await home.run(target);assert.deepEqual(events,[]);
 let finish;home.getContext=()=>new Promise(resolve=>finish=resolve);
 const running=home.run(target);await assert.rejects(home.run(target),/归位/);finish(context);home.getContext=async()=>context;await running;
});

test('single-arm home plans and executes only the requested arm without other-arm feedback',async()=>{
 for(const arm of ['left','right']){
  const {home,context,events}=fixture();
  context.actual=Object.fromEntries(names(arm).map(name=>[name,.3]));
  const requested=[arm];
  const running=home.run(target,requested);requested[0]=arm==='left'?'right':'left';
  await running;
  assert.deepEqual(events,[`plan-${arm}`,`execute-${arm}`]);
 }
});

test('invalid home arm selection never starts planning or execution',async()=>{
 for(const arms of [[],['torso'],['left','left'],'left']){
  const {home,events}=fixture();
  await assert.rejects(home.run(target,arms));
  assert.deepEqual(events,[]);assert.equal(home.running,false);
 }
});

test('controller success with a bent wrist must fail home and never move the next arm',async()=>{
 const {home,events}=fixture();home.confirm=async arm=>{events.push(`confirm-${arm}`);throw Error('J6 未到位');};
 await assert.rejects(home.run(target),/J6/);
 assert.deepEqual(events,['plan-left','execute-left','confirm-left']);assert.equal(home.phase,'failed');
});
test('even already-home feedback must be confirmed before reporting home complete',async()=>{
 const {home,context,events}=fixture();context.actual={...target};home.confirm=async arm=>events.push(`confirm-${arm}`);
 await home.run(target);assert.deepEqual(events,['confirm-left','confirm-right']);
});

test('each arm restores its gripper after joint arrival and before the next arm moves',async()=>{
 const {home,events}=fixture();home.restoreGripper=async(arm,targets)=>{events.push(`gripper-${arm}`);assert.equal(targets[`openarm_${arm}_finger_joint1`],0);};
 await home.run(target);
 assert.deepEqual(events,['plan-left','execute-left','gripper-left','plan-right','execute-right','gripper-right']);
});
test('gripper failure or cancellation prevents any next-arm restore',async()=>{
 for(const cancel of [false,true]){
  const {home,events}=fixture();home.restoreGripper=async()=>{if(cancel)home.cancel();else throw Error('夹爪未到位');};
  await assert.rejects(home.run(target),cancel?/取消/:/夹爪/);
  assert.ok(!events.includes('plan-right'));assert.notEqual(home.phase,'done');
 }
});
