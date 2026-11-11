import {test} from 'node:test';
import assert from 'node:assert/strict';
import * as grip from './gripper.js';
const name='openarm_right_finger_joint1',limits={[name]:{lower:0,upper:.044}};
const states=['open','closed'].map((state,i)=>({group:'right_gripper',name:state,joints:[{name,value:i?'0':'.044'}]}));
test('gripper open and close use verified single-finger SRDF targets and linear tolerances',()=>{
 const goals=grip.gripperTargets(states,limits,'right');
 assert.deepEqual(goals,{open:.044,closed:0});
 const c=grip.gripperConstraints('right',goals.open,limits);
 assert.deepEqual(c.joint_constraints,[{joint_name:name,position:.044,tolerance_above:.0001,tolerance_below:.0001,weight:1}]);
});
test('missing, duplicate, wrong-arm, malformed or out-of-limit gripper states refuse control',()=>{
 for(const mutate of [s=>s.pop(),s=>s.push(s[0]),s=>s[0].joints[0].name='openarm_left_finger_joint1',s=>s[0].joints[0].value='',s=>s[0].joints[0].value='NaN',s=>s[0].joints[0].value='.1']){
  const data=structuredClone(states);mutate(data);assert.throws(()=>grip.gripperTargets(data,limits,'right'));
 }
});
test('gripper never enables without explicit coordinator capability and fresh finger feedback',()=>{
 const state={features:{gripper:{right:true}}};
 assert.equal(grip.gripperReady(state,'right',{state:'live',value:.02}),true);
 assert.equal(grip.gripperReady({...state,features:{}},'right',{state:'live',value:.02}),false);
 for(const measurement of [{state:'stale',value:null},{state:'missing',value:null},{state:'live',value:NaN}])assert.equal(grip.gripperReady(state,'right',measurement),false);
});
