import {test} from 'node:test';
import assert from 'node:assert/strict';
import * as execution from './execution.js';
test('轨迹延迟启动不能覆盖用户的取消请求',()=>{
  const sent=[];
  const cancel=new execution.Cancellation(id=>sent.push(id));
  cancel.begin('goal-a');
  cancel.request();
  assert.deepEqual(sent,['goal-a']);
  cancel.retry('other-goal');
  assert.deepEqual(sent,['goal-a']);
  cancel.retry('goal-a');
  assert.deepEqual(sent,['goal-a','goal-a']);
  cancel.finish();
  cancel.retry('goal-a');
  assert.equal(sent.length,2);
  cancel.begin('goal-b');
  cancel.retry('goal-b');
  assert.equal(sent.length,2);
});
test('未启用动作线程时拒绝执行配置',()=>{
  assert.throws(()=>execution.validateBridge({values:[{type:1,bool_value:false}]}));
  assert.throws(()=>execution.validateBridge({values:[]}));
  assert.doesNotThrow(()=>execution.validateBridge({values:[{type:1,bool_value:true}]}));
});
test('MoveIt 中断不能误报完成或普通失败',()=>{
  assert.equal(execution.executionOutcome({result:true,status:6,values:{error_code:{val:-7}}}), 'canceled');
  assert.equal(execution.executionOutcome({result:true,status:5,values:{error_code:{val:-7}}}), 'canceled');
  assert.equal(execution.executionOutcome({result:true,status:4,values:{error_code:{val:1}}}), 'success');
  assert.equal(execution.executionOutcome({result:false,status:0,values:'failed'}), 'failed');
  assert.equal(execution.executionOutcome({result:true,status:6,values:{error_code:{val:-4}}}), 'failed');
});
test('识别完整实机或虚拟双臂，拒绝混用及未知组件',()=>{
 assert.equal(typeof execution.hardwareMode,'function');
 const components=['left','right'].map(arm=>({name:`openarm_${arm}_hardware_interface`,class_type:'openarm_hardware/OpenArmHW',state:{label:'active'}}));
 assert.equal(execution.hardwareMode(components),'real');
 assert.equal(execution.hardwareMode(components.map(c=>({...c,class_type:'mock_components/GenericSystem'}))),'mock');
 assert.throws(()=>execution.hardwareMode([components[0]]));
 assert.throws(()=>execution.hardwareMode([components[0],{...components[1],class_type:'mock_components/GenericSystem'}]));
 assert.throws(()=>execution.hardwareMode(components.map(c=>({...c,state:{label:'unconfigured'}}))));
});
test('reconnection identifies real hardware with either or both arms normally powered off',()=>{
 for(const states of [['inactive','active'],['active','inactive'],['inactive','inactive']]){
  const components=['left','right'].map((arm,i)=>({name:`openarm_${arm}_hardware_interface`,class_type:'openarm_hardware/OpenArmHW',state:{label:states[i]}}));
  assert.equal(execution.hardwareMode(components),'real');
 }
});
