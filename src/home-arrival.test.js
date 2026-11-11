import {test} from 'node:test';
import assert from 'node:assert/strict';
import {HomeArrival} from './home.js';
const target=Object.fromEntries(Array.from({length:7},(_,i)=>[`openarm_right_joint${i+1}`,0]));
const snapshot=(at,overrides={})=>({positions:{...target,...overrides},received:Object.fromEntries(Object.keys(target).map(n=>[n,at]))});
test('a successful action cannot hide a sagging wrist, or replace the fixed home target',()=>{
 const check=new HomeArrival('right',target,0);
 for(let at=100;at<=1500;at+=100)assert.equal(check.observe(snapshot(at,{openarm_right_joint6:.12}),at).settled,false);
 const result=check.observe(snapshot(1600,{openarm_right_joint6:.12}),1600);
 assert.equal(result.worst,'openarm_right_joint6');assert.equal(result.target,0);assert.equal(result.actual,.12);assert.equal(result.error,.12);
 assert.equal(target.openarm_right_joint6,0);
});
test('home needs a full second of new samples for all seven joints, ignoring gripper drift',()=>{
 const check=new HomeArrival('right',target,100);
 for(let at=200;at<1200;at+=100)assert.equal(check.observe(snapshot(at,{openarm_right_finger_joint1:at}),at).settled,false);
 assert.equal(check.observe(snapshot(1200),1200).settled,true);
});
test('stale, missing, pre-execution or reused feedback cannot confirm home',()=>{
 for(const kind of ['reused','missing','old','gap']){
  const check=new HomeArrival('right',target,100);
  for(let at=200;at<=1500;at+=100){
   const data=snapshot(kind==='reused'?200:kind==='old'?50:at);
   if(kind==='missing')delete data.received.openarm_right_joint7;
   if(kind==='gap'&&at>500&&at<1400)continue;
   assert.equal(check.observe(data,at).settled,false,kind);
  }
 }
});
test('passing through home or oscillating inside its angle tolerance is not settled',()=>{
 const check=new HomeArrival('right',target,0);
 for(let at=100;at<=1500;at+=100)assert.equal(check.observe(snapshot(at,{openarm_right_joint5:at%200?.005:-.005}),at).settled,false);
});

test('combined home cannot pass with an open or stale gripper despite settled arm joints',()=>{
 const goals={...target,openarm_right_finger_joint1:0};
 const check=new HomeArrival('right',goals,0,true);
 for(let at=100;at<=1500;at+=100){const data=snapshot(at,{openarm_right_finger_joint1:.044});data.received.openarm_right_finger_joint1=at;assert.equal(check.observe(data,at).settled,false);}
 const passing=new HomeArrival('right',goals,0,true);
 let result;
 for(let at=100;at<=1200;at+=100){const data=snapshot(at,{openarm_right_finger_joint1:.0003});data.received.openarm_right_finger_joint1=at;result=passing.observe(data,at);}
 assert.equal(result.settled,true);
 const data=snapshot(1300,{openarm_right_finger_joint1:0});data.received.openarm_right_finger_joint1=700;
 assert.equal(passing.observe(data,1300).settled,false);
});
