import {test} from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';

const path = new URL('./official_robot_model.js', import.meta.url);
test('real state expiry, invalid numbers and incomplete joints never become live', async () => {
  assert.ok((await import(path.href)).ModelState, 'model state must be implemented');
  const {ModelState} = await import(path.href);
  const state = new ModelState(['j1','j2']);
  assert.equal(state.status(0), 'waiting');
  state.accept({positions:{j1:.3,j2:.4},complete:true,age_ms:0}, 100);
  assert.equal(state.status(200), 'live');
  assert.equal(state.status(701), 'stale');
  state.accept({positions:{j1:NaN,j2:0},complete:true,age_ms:0}, 702);
  assert.equal(state.status(702), 'stale');
  state.accept({positions:{j1:.2},complete:false,age_ms:0}, 703);
  assert.equal(state.status(703), 'incomplete');
});
test('ROS right handed basis and URDF rotation precede joint movement', async () => {
  const {rosToXR, forwardKinematics} = await import(path.href);
  assert.deepEqual(rosToXR([1,2,3]), [-2,3,-1]);
  const joints=[{name:'j',parent:'world',child:'tip',type:'revolute',xyz:[1,0,0],rpy:[0,0,Math.PI/2],axis:[0,0,1]}];
  const matrix=forwardKinematics(joints,{j:Math.PI/2}).tip;
  assert.ok(Math.abs(matrix[0]+1)<1e-6);
  assert.equal(matrix[12],1);
});
test('packaged model contains actual v1 visuals and measured gripper mimic', async () => {
  const model=JSON.parse(readFileSync(new URL('./official_robot_model.json',import.meta.url)));
  assert.ok(model.visuals.length>=20);
  assert.ok(Object.values(model.meshes).every(m=>m.length>=9 && m.every(Number.isFinite)));
  const {forwardKinematics}=await import(path.href);
  const m=forwardKinematics(model.joints, {openarm_left_finger_joint1:.02});
  const a=m.openarm_left_right_finger, b=m.openarm_left_left_finger;
  assert.ok(Math.hypot(a[12]-b[12],a[13]-b[13],a[14]-b[14])>.049);
});

test('headset frame echo bounds queue age without comparing device wall clocks', async()=>{
  const {measuredAge}=await import(path.href);
  assert.equal(typeof measuredAge,'function');
  assert.equal(measuredAge({age_ms:20,headset_time_ms:100},150),70);
  assert.equal(measuredAge({age_ms:0,sent_unix_ms:Date.now()},150),Infinity);
  assert.equal(measuredAge({age_ms:0,headset_time_ms:160},150),Infinity);
  assert.equal(measuredAge({age_ms:0,headset_time_ms:100},800),700);
});
