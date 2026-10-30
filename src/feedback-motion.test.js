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
 assert.equal(tracker.motion('left',1100),'unknown');
 assert.equal(tracker.motion('right',1100),'moving');
 for(let time=1200;time<=2200;time+=100){
  tracker.update(names('left'),[0,0,0,0,0,0,0],time);
  tracker.update(names('right'),[0.02,0,0,0,0,0,0],time);
 }
 assert.equal(tracker.motion('left',2200),'stopped');
 assert.equal(tracker.motion('right',2200),'stopped');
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
 assert.equal(tracker.motion('left',4100),'unknown');
});

test('停稳后的有界位置抖动不会让运动灯一直亮着',()=>{
 const tracker=new JointFeedback();
 tracker.update(names('left'),[0,0,0,0,0,0,0],1000);
 tracker.update(names('left'),[0.02,0,0,0,0,0,0],1100);
 assert.equal(tracker.motion('left',1100),'moving');
 // 位置往返抖动，速度反馈也有噪声，但没有持续位移。
 for(let time=1200;time<=3300;time+=100){
  const noise=time%200===0?0.0006:-0.0006;
  tracker.update(names('left'),[0.02+noise,noise,0,0,0,0,0],time,{velocity:[0.02,-0.02,0,0,0,0,0]});
 }
 assert.equal(tracker.motion('left',3300),'stopped');
});

test('连续缓慢运动需要累计位移，不能因单帧变化小而显示静止',()=>{
 const tracker=new JointFeedback();
 for(let time=1000;time<=2200;time+=10){
  tracker.update(names('left'),[0,0,0,0,0,0,(time-1000)*0.000005],time);
 }
 assert.equal(tracker.motion('left',2200),'moving');
});

test('运动反馈中断不能靠计时自动变成静止，恢复后重新观察',()=>{
 const tracker=new JointFeedback();
 tracker.update(names('left'),[0,0,0,0,0,0,0],1000);
 tracker.update(names('left'),[0.02,0,0,0,0,0,0],1100);
 assert.equal(tracker.motion('left',1100),'moving');
 assert.equal(tracker.motion('left',1700),'unknown');
 tracker.update(names('left'),[0.02,0,0,0,0,0,0],1800);
 assert.equal(tracker.motion('left',1800),'unknown');
 for(let time=1900;time<=2800;time+=100)tracker.update(names('left'),[0.02,0,0,0,0,0,0],time);
 assert.equal(tracker.motion('left',2800),'stopped');
});
