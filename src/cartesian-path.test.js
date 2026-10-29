import {test} from 'node:test';
import assert from 'node:assert/strict';
import {cartesianPathConstraints,validateCartesianTrajectory} from './cartesian-path.js';

const names=Array.from({length:7},(_,i)=>`openarm_left_joint${i+1}`);
const start=Object.fromEntries(names.map(n=>[n,0]));
const limits=Object.fromEntries(names.map(n=>[n,{lower:-2,upper:2}]));
function trajectory(values){return {joint_trajectory:{joint_names:[...names],points:values.map((v,i)=>({positions:[v,0,0,0,0,0,0],time_from_start:{sec:i,nanosec:0}}))}};}

test('Cartesian planning constrains all seven joints near measured posture and keeps TCP orientation throughout the path',()=>{
 const constraints=cartesianPathConstraints('left',start,limits,{x:0,y:0,z:0,w:1});
 assert.equal(constraints.joint_constraints.length,7);
 const joint=constraints.joint_constraints[0];
 assert.equal(joint.position,0);assert.ok(joint.tolerance_above>1&&joint.tolerance_above<1.05);
 assert.equal(constraints.orientation_constraints[0].link_name,'openarm_left_hand_tcp');
 assert.equal(constraints.orientation_constraints[0].header.frame_id,'world');
});

test('posture constraints never extend beyond the URDF joint limits',()=>{
 const constraints=cartesianPathConstraints('left',{...start,[names[0]]:1.9},limits,{x:0,y:0,z:0,w:1});
 assert.ok(Math.abs(constraints.joint_constraints[0].tolerance_above-.1)<1e-10);
 assert.throws(()=>cartesianPathConstraints('left',{...start,[names[0]]:3},limits,{x:0,y:0,z:0,w:1}));
});

test('planning an already solved ghost uses joint bounds without an unnecessary orientation constraint over the whole path',()=>{
 const constraints=cartesianPathConstraints('left',start,limits);
 assert.equal(constraints.joint_constraints.length,7);
 assert.deepEqual(constraints.orientation_constraints??[],[]);
});

test('a path ending away from the solved ghost cannot become executable',()=>{
 assert.throws(()=>validateCartesianTrajectory(trajectory([0,.1]),'left',start,limits,{...start,[names[0]]:.2}));
 assert.doesNotThrow(()=>validateCartesianTrajectory(trajectory([0,.2]),'left',start,limits,{...start,[names[0]]:.2}));
});

test('a short continuous seven-joint path from the actual start is accepted',()=>{
 assert.doesNotThrow(()=>validateCartesianTrajectory(trajectory([0,.1,.2]),'left',start,limits));
});

test('large intermediate turns are rejected even if the endpoint returns near its start',()=>{
 assert.throws(()=>validateCartesianTrajectory(trajectory([0,1.5,.02]),'left',start,limits));
});

test('back-and-forth joint travel cannot conceal an unreasonable detour inside the posture bounds',()=>{
 assert.throws(()=>validateCartesianTrajectory(trajectory([0,.8,-.8,0]),'left',start,limits));
});

test('foreign or duplicate joints, invalid times, nonfinite values and stale starts cannot become executable previews',()=>{
 const variants=[
  jt=>jt.joint_names[0]='openarm_right_joint1',
  jt=>jt.joint_names[0]=jt.joint_names[1],
  jt=>jt.points[1].positions[1]=NaN,
  jt=>jt.points[1].time_from_start.sec=0,
  jt=>jt.points[0].positions[0]=.1,
  jt=>jt.points[1].positions.pop()
 ];
 for(const change of variants){const data=trajectory([0,.1]);change(data.joint_trajectory);assert.throws(()=>validateCartesianTrajectory(data,'left',start,limits));}
});
