import {test} from 'node:test';
import assert from 'node:assert/strict';
import {MODES,canSwitchMode,modeControls,modeLabel} from './motion-mode.js';

test('模式切换只被规划、执行、归位挡住',()=>{
 assert.equal(canSwitchMode({}),true);
 assert.equal(canSwitchMode({busy:true}),false);
 assert.equal(canSwitchMode({executing:true}),false);
 assert.equal(canSwitchMode({homing:true}),false);
 assert.equal(canSwitchMode({busy:false,executing:false,homing:false}),true);
});

test('两种输入方式严格互斥：非当前模式的控制一律禁用',()=>{
 const numeric=modeControls('numeric',{ready:true});
 assert.deepEqual(numeric.numeric,{inputs:true,planJoint:true,planXyz:true,sync:true});
 assert.deepEqual(numeric.jog,{pad:false,rates:false,plan:false,reset:false,focus:false});
 const jog=modeControls('jog',{ready:true});
 assert.deepEqual(jog.jog,{pad:true,rates:true,plan:true,reset:true,focus:true});
 assert.deepEqual(jog.numeric,{inputs:false,planJoint:false,planXyz:false,sync:false});
});

test('未就绪或输入被锁时，当前模式的控制也禁用',()=>{
 const notReady=modeControls('jog',{ready:false});
 assert.deepEqual(notReady.jog,{pad:false,rates:false,plan:false,reset:false,focus:false});
 const locked=modeControls('numeric',{ready:true,inputLocked:true});
 assert.deepEqual(locked.numeric,{inputs:false,planJoint:false,planXyz:false,sync:false});
});

test('模式名称对应关节 / XYZ 目标与笛卡尔点动',()=>{
 assert.deepEqual(MODES,['numeric','jog']);
 assert.equal(modeLabel('numeric'),'关节 / XYZ 目标');
 assert.equal(modeLabel('jog'),'笛卡尔点动');
});
