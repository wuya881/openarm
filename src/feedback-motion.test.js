import {test} from 'node:test';
import assert from 'node:assert/strict';
import {JointFeedback} from './feedback.js';

const names=arm=>Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`);
test('运动灯按所选臂的连续关节反馈判断，过期和清空后不显示静止',()=>{
 const tracker=new JointFeedback();
 assert.equal(tracker.motion('left',1000),'unknown');
 tracker.update(names('left'),[0,0,0,0,0,0,0],1000);
 assert.equal(tracker.motion('left',1000),'unknown');
 tracker.update(names('left'),[0,0,0,0,0,0,0],1100);
 tracker.update(names('right'),[0,0,0,0,0,0,0],1000);
 tracker.update(names('right'),[0.02,0,0,0,0,0,0],1100);
 assert.equal(tracker.motion('left',1100),'stopped');
 assert.equal(tracker.motion('right',1100),'moving');
 tracker.update(names('right'),[0.02,0,0,0,0,0,0],1600);
 assert.equal(tracker.motion('right',1600),'stopped');
 assert.equal(tracker.motion('left',3700),'unknown');
 tracker.clear();
 assert.equal(tracker.motion('right',1600),'unknown');
});
test('断流后的第一帧不能跨越中断误判运动，也不能把微小噪声当成移动',()=>{
 const tracker=new JointFeedback();
 tracker.update(names('left'),[0,0,0,0,0,0,0],1000);
 tracker.update(names('left'),[1,0,0,0,0,0,0],4000);
 assert.equal(tracker.motion('left',4000),'unknown');
 tracker.update(names('left'),[1.000001,0,0,0,0,0,0],4100);
 assert.equal(tracker.motion('left',4100),'stopped');
});
