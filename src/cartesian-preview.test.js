import {test} from 'node:test';
import assert from 'node:assert/strict';
import {CartesianPreview} from './cartesian-preview.js';
import {CartesianTarget} from './cartesian-target.js';
import {officialFixture} from '../tools/fixtures/official-fk-fixture.js';

function fixture(arm='left'){
 const f=officialFixture(arm,[0,0,0,0,0,0,0]),applied=[],issues=[];
 const context={ready:true,editing:true,arm,session:'s',generation:1,actual:{...f.actual},limits:f.limits,anchor:{...f.actual}};
 const preview=new CartesianPreview({context:()=>context,evaluate:f.evaluate,
  apply:values=>applied.push(values),report:text=>issues.push(text)});
 return {...f,preview,context,applied,issues};
}

test('short-click release updates the complete ghost before path planning begins, without waiting for ROS IK',async()=>{
 for(const arm of ['left','right']){
  const f=fixture(arm),pose=f.evaluate(f.actual);let planningGhost;
  const target=new CartesianTarget({context:()=>({...f.context,pose}),
   preview:goal=>f.preview.update(goal),
   plan:async()=>{planningGhost=f.applied.at(-1);return {};}});
  target.press('pointer','ArrowRight');await target.release('pointer');
  assert.equal(planningGhost,undefined);
  await target.requestPlan();
  assert.ok(planningGhost&&f.names.some(n=>Math.abs(planningGhost[n])>.001));
  const ghostPose=f.evaluate(planningGhost);
  assert.ok(Math.abs(ghostPose.position[0]-pose.position[0]-.002)<.0005);
  assert.deepEqual(f.context.actual,f.actual);
 }
});

test('successive XYZ ticks update articulated geometry immediately, including updates less than 100 ms apart',()=>{
 const f=fixture(),goal=f.evaluate(f.actual);
 f.preview.update(goal);
 goal.position[0]+=.002;f.preview.update(goal);
 goal.position[0]+=.002;f.preview.update(goal);
 assert.equal(f.applied.length,3);
 assert.ok(Math.abs(f.evaluate(f.applied.at(-1)).position[0]-goal.position[0])<.0005);
 assert.deepEqual(f.context.actual,f.actual);
});

test('stale feedback, changed physical pose and non-editing state cannot update the ghost',()=>{
 for(const change of [c=>c.ready=false,c=>c.editing=false,c=>c.actual.openarm_left_joint1=.2]){
  const f=fixture();change(f.context);const goal=f.evaluate(f.actual);goal.position[0]+=.002;
  f.preview.update(goal);assert.equal(f.applied.length,0);
 }
});

test('unreachable geometry retains the last valid ghost and reports the inability to follow the target',()=>{
 const f=fixture(),goal=f.evaluate(f.actual);goal.position[0]+=.002;f.preview.update(goal);
 assert.equal(f.applied.length,1);
 goal.position[0]+=10;assert.equal(f.preview.update(goal),false);
 assert.equal(f.applied.length,1);assert.match(f.issues.at(-1),/不可达|无法/);
});

test('reset clears the preview seed and malformed targets cannot change geometry',()=>{
 const f=fixture(),goal=f.evaluate(f.actual);goal.position[0]+=.002;f.preview.update(goal);
 f.preview.clear();assert.equal(f.preview.seed,null);
 f.preview.update({...goal,position:[NaN,0,0]});assert.equal(f.applied.length,1);assert.ok(f.issues.at(-1));
});
