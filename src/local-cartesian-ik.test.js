import {test} from 'node:test';
import assert from 'node:assert/strict';
import {solveCartesianPreview} from './local-cartesian-ik.js';
import {officialFixture} from '../tools/fixtures/official-fk-fixture.js';

test('official URDF IK moves the articulated TCP along all six axes on either arm without a service',()=>{
 for(const arm of ['left','right'])for(let axis=0;axis<3;axis++)for(const sign of [-1,1]){
  const f=officialFixture(arm,arm==='left'?[-.25,-.5,-.2,1.1,-.1,-.1,.1]:[.25,.5,.2,1.1,.1,.1,-.1]);
  const goal=structuredClone(f.evaluate(f.actual));goal.position[axis]+=.005*sign;
  const original={...f.actual};
  const result=solveCartesianPreview({arm,goal,seed:f.actual,anchor:f.actual,limits:f.limits,evaluate:f.evaluate});
  assert.ok(result.positionError<.0005,`${arm} axis ${axis} sign ${sign}: ${result.positionError}`);
  assert.ok(result.orientationError<.02);
  assert.ok(Math.max(...f.names.map(n=>Math.abs(result.values[n]-f.actual[n])))>.001);
  assert.deepEqual(f.actual,original);
 }
});

test('single 2 mm X and Z clicks from the official home pose update the full ghost immediately',()=>{
 for(const arm of ['left','right'])for(const axis of [0,2]){
  const f=officialFixture(arm,[0,0,0,0,0,0,0]);
  const goal=f.evaluate(f.actual);goal.position[axis]+=.002;
  const result=solveCartesianPreview({arm,goal,seed:f.actual,anchor:f.actual,limits:f.limits,evaluate:f.evaluate});
  assert.ok(result.positionError<.0005,`${arm}: ${result.positionError}`);
  assert.ok(result.orientationError<.02);
  assert.ok(f.names.some(n=>Math.abs(result.values[n])>.001));
 }
});

test('unreachable targets stay within URDF limits and the local neighborhood and report residual error',()=>{
 const f=officialFixture('left',[0,0,0,0,0,0,0]),goal=f.evaluate(f.actual);goal.position[0]+=10;
 const result=solveCartesianPreview({arm:'left',goal,seed:f.actual,anchor:f.actual,limits:f.limits,evaluate:f.evaluate});
 assert.ok(result.positionError>9);
 for(const n of f.names){assert.ok(Number.isFinite(result.values[n]));assert.ok(Math.abs(result.values[n]-f.actual[n])<=.180001);assert.ok(result.values[n]>=f.limits[n].lower&&result.values[n]<=f.limits[n].upper);}
});
