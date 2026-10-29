import {test} from 'node:test';
import assert from 'node:assert/strict';
import {JointFeedback} from './feedback.js';

test('遥测按关节名称读取 ROS 原始角度、速度与扭矩，零值有效',()=>{
 const feedback=new JointFeedback();
 feedback.update(['openarm_left_joint2','openarm_left_joint1'],[0.2,0],1000,{velocity:[-0.3,0],effort:[1.4,0]});
 assert.deepEqual(feedback.measurement('openarm_left_joint1','position',1001),{state:'live',value:0});
 assert.deepEqual(feedback.measurement('openarm_left_joint2','velocity',1001),{state:'live',value:-0.3});
 assert.deepEqual(feedback.measurement('openarm_left_joint2','effort',1001),{state:'live',value:1.4});
 assert.equal(feedback.measurement('openarm_left_joint1','effort',1001).value,0);
});

test('未提供或无效的可选字段不能沿用旧值，也不能影响另一只臂',()=>{
 const feedback=new JointFeedback();
 feedback.update(['openarm_left_joint1'],[0],1000,{velocity:[1],effort:[2]});
 feedback.update(['openarm_right_joint1'],[0.5],1100,{velocity:[3],effort:[4]});
 feedback.update(['openarm_left_joint1'],[0.1],1200,{velocity:[],effort:[NaN]});
 assert.deepEqual(feedback.measurement('openarm_left_joint1','velocity',1201),{state:'missing',value:null});
 assert.deepEqual(feedback.measurement('openarm_left_joint1','effort',1201),{state:'missing',value:null});
 assert.equal(feedback.measurement('openarm_right_joint1','effort',1201).value,4);
 feedback.update(['openarm_left_joint1'],[0.2],1300,{velocity:[1,2],effort:[null]});
 assert.equal(feedback.measurement('openarm_left_joint1','velocity',1301).state,'missing');
 assert.equal(feedback.measurement('openarm_left_joint1','effort',1301).state,'missing');
});

test('过期、未接收和断开连接都不继续显示实时遥测',()=>{
 const feedback=new JointFeedback();
 assert.equal(feedback.measurement('openarm_left_joint1','position',1000).state,'waiting');
 feedback.update(['openarm_left_joint1'],[0],1000,{velocity:[0],effort:[0]});
 for(const field of ['position','velocity','effort'])assert.deepEqual(feedback.measurement('openarm_left_joint1',field,3500),{state:'stale',value:null});
 feedback.clear();
 assert.equal(feedback.measurement('openarm_left_joint1','effort',3501).state,'waiting');
});
