import {test} from "node:test";import assert from "node:assert/strict";import {validatePositions,startChanged,buildJointConstraints,buildPoseConstraints} from "./motion.js";
test("反馈按名称匹配，不依赖数组顺序",()=>assert.deepEqual(validatePositions(["j3","j1"],[0.3,0.1]),{j3:0.3,j1:0.1}));
test("缺少位置或非数字反馈被拒绝",()=>{assert.throws(()=>validatePositions(["j1","j2"],[0]));assert.throws(()=>validatePositions(["j1"],[NaN]));});
test("规划起点偏移及反馈缺失使路径过期",()=>{assert.equal(startChanged({j1:0},{j1:0.04}),true);assert.equal(startChanged({j1:0},{}),true);assert.equal(startChanged({j1:0},{j1:0.001}),false);});
test("规划目标强制关节限位",()=>assert.throws(()=>buildJointConstraints({j1:2},["j1"],{j1:{lower:-1,upper:1}})));
test("XYZ 目标保持指定朝向并使用 world",()=>{const q={x:0,y:0,z:0.707,w:0.707};const c=buildPoseConstraints("tcp",[0.2,0.1,0.4],q);assert.deepEqual(c.orientation_constraints[0].orientation,q);assert.equal(c.position_constraints[0].header.frame_id,"world");assert.throws(()=>buildPoseConstraints("tcp",[NaN,0,0],q));});
