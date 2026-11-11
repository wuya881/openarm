import {test} from "node:test";import assert from "node:assert/strict";import {validatePositions,startChanged,buildJointConstraints,buildPoseConstraints} from "./motion.js";
import * as motion from './motion.js';
test("反馈按名称匹配，不依赖数组顺序",()=>assert.deepEqual(validatePositions(["j3","j1"],[0.3,0.1]),{j3:0.3,j1:0.1}));
test("缺少位置或非数字反馈被拒绝",()=>{assert.throws(()=>validatePositions(["j1","j2"],[0]));assert.throws(()=>validatePositions(["j1"],[NaN]));});
test("规划起点偏移及反馈缺失使路径过期",()=>{assert.equal(startChanged({j1:0},{j1:0.04}),true);assert.equal(startChanged({j1:0},{}),true);assert.equal(startChanged({j1:0},{j1:0.001}),false);});
test("规划目标强制关节限位",()=>assert.throws(()=>buildJointConstraints({j1:2},["j1"],{j1:{lower:-1,upper:1}})));
test("XYZ 目标保持指定朝向并使用 world",()=>{const q={x:0,y:0,z:0.707,w:0.707};const c=buildPoseConstraints("tcp",[0.2,0.1,0.4],q);assert.deepEqual(c.orientation_constraints[0].orientation,q);assert.equal(c.position_constraints[0].header.frame_id,"world");assert.throws(()=>buildPoseConstraints("tcp",[NaN,0,0],q));});

test('同步零位附近的负反馈生成合法目标，保留原始起点和夹爪反馈',()=>{
 const name='openarm_right_joint4',finger='openarm_right_finger_joint1';
 const actual=Object.freeze({[name]:-.0005722133211261138,[finger]:-.0004});
 const limits={[name]:{lower:0,upper:2.443461},[finger]:{lower:0,upper:.044}};
 const target=motion.jointTargetsFromFeedback?.(actual,[name],limits);
 assert.deepEqual(target,{[name]:0,[finger]:-.0004});
 assert.equal(buildJointConstraints(target,[name],limits).joint_constraints[0].position,0);
 const request=motion.planRequest('right_arm',actual,buildJointConstraints(target,[name],limits),.05);
 assert.equal(request.motion_plan_request.start_state.joint_state.position[0],-.0005722133211261138);
 assert.equal(actual[name],-.0005722133211261138);
});

test('同步只处理边界附近的小偏差，较大越界仍被严格拒绝',()=>{
 const name='openarm_left_joint4',limits={[name]:{lower:0,upper:2.443461}};
 for(const [value,want] of [[.4,.4],[-.0006,0],[2.444061,2.443461],[-.002,-.002],[2.445461,2.445461]]){
  const target=motion.jointTargetsFromFeedback?.({[name]:value},[name],limits);
  assert.deepEqual(target,{[name]:want});
  if(value<-.001||value>2.444461)assert.throws(()=>buildJointConstraints(target,[name],limits),/限位/);
  else assert.equal(buildJointConstraints(target,[name],limits).joint_constraints[0].position,want);
 }
 // Directly requested out-of-range targets do not receive a blanket tolerance.
 assert.throws(()=>buildJointConstraints({[name]:-.0006},[name],limits),/限位/);
});
test('successful motion keeps commanded wrist targets instead of adopting sagged feedback',()=>{
 const targets={openarm_right_joint1:0,openarm_right_joint6:0,openarm_left_joint6:.4};
 const actual={...targets,openarm_right_joint6:.12};
 const trajectory={joint_trajectory:{joint_names:['openarm_right_joint1','openarm_right_joint6'],points:[{positions:[.5,0]}]}};
 assert.deepEqual(motion.targetsAfterExecution(targets,trajectory),{openarm_right_joint1:.5,openarm_right_joint6:0,openarm_left_joint6:.4});
 assert.equal(actual.openarm_right_joint6,.12);
});
