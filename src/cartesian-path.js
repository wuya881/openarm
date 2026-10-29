import {buildJointConstraints,buildPoseConstraints} from './motion.js';

const excursion=Math.PI/3;
const travelBudget=Math.PI/2;
const armNames=arm=>Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`);

// Conservative bounds for incremental target edits, not general arm repositioning.
export function cartesianPathConstraints(arm,start,limits,orientation){
 const names=armNames(arm),joints=buildJointConstraints(start,names,limits).joint_constraints;
 for(const joint of joints){
  const {lower,upper}=limits[joint.joint_name];
  joint.tolerance_above=Math.min(excursion,upper-joint.position);
  joint.tolerance_below=Math.min(excursion,joint.position-lower);
 }
 if(!orientation)return {name:'虚影关节姿态邻域',joint_constraints:joints};
 const constraint=buildPoseConstraints(`openarm_${arm}_hand_tcp`,[0,0,0],orientation).orientation_constraints[0];
 for(const axis of ['x','y','z'])constraint[`absolute_${axis}_axis_tolerance`]=.08;
 return {name:'保持当前姿态邻域',joint_constraints:joints,orientation_constraints:[constraint]};
}

export function validateCartesianTrajectory(trajectory,arm,start,limits,target=null){
 const jt=trajectory?.joint_trajectory,names=jt?.joint_names,points=jt?.points,expected=armNames(arm);
 if(!Array.isArray(names)||names.length!==7||new Set(names).size!==7||!expected.every(n=>names.includes(n))||!points?.length)throw Error('路径不是所选臂的完整七关节轨迹');
 let previousTime=-1,previous=null;
 const travel=names.map(()=>0);
 for(const point of points){
  const duration=point.time_from_start,values=point.positions;
  if(!duration||!Number.isInteger(duration.sec)||duration.sec<0||!Number.isInteger(duration.nanosec)||duration.nanosec<0||duration.nanosec>=1e9)throw Error('路径时间无效');
  const time=duration.sec+duration.nanosec/1e9;
  if(time<=previousTime||!Array.isArray(values)||values.length!==7)throw Error('路径时间或关节数据不完整');
  values.forEach((value,i)=>{
   const name=names[i],limit=limits[name],anchor=start[name];
   if(!Number.isFinite(value)||!Number.isFinite(anchor)||!limit||value<limit.lower||value>limit.upper)throw Error('路径超出关节限位：'+name);
   if(!previous&&Math.abs(value-anchor)>.01)throw Error('路径起点与实测姿态不一致');
   if(Math.abs(value-anchor)>excursion+1e-6)throw Error('目标调整需要过大关节转动，请缩小目标偏移');
   if(previous)travel[i]+=Math.abs(value-previous[i]);
   if(travel[i]>travelBudget+1e-6)throw Error('路径关节往返过大，请调整目标后重新规划');
  });
  previous=values;previousTime=time;
 }
 if(target&&names.some((name,i)=>!Number.isFinite(target[name])||Math.abs(previous[i]-target[name])>.006))
  throw Error('路径终点与虚影关节姿态不一致，请重新规划');
}
