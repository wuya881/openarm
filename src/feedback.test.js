import {test} from "node:test";
import assert from "node:assert/strict";
import {JointFeedback,planPowerValid} from "./feedback.js";
test("分臂反馈合并，旧臂数据不会因另一臂更新变新",()=>{
 const tracker=new JointFeedback();
 tracker.update(Array.from({length:7},(_,i)=>"openarm_left_joint"+(i+1)),[0,0,0,0,0,0,0],1000);
 assert.equal(tracker.fresh("left",1000),true);
 assert.equal(tracker.fresh("right",1000),false);
 tracker.update(Array.from({length:7},(_,i)=>"openarm_right_joint"+(i+1)),[1,1,1,1,1,1,1],3600);
 assert.equal(tracker.fresh("left",3600),false);
 assert.equal(tracker.fresh("right",3600),true);
 assert.equal(tracker.positions.openarm_left_joint1,0);
 assert.equal(tracker.positions.openarm_right_joint1,1);
});
test("同姿态下的上下电切换也使旧规划失效",()=>{
 assert.equal(planPowerValid(3,{generation:3,ready:true,busy:false}),true);
 assert.equal(planPowerValid(3,{generation:4,ready:true,busy:false}),false);
 assert.equal(planPowerValid(3,{generation:3,ready:true,busy:true}),false);
});
