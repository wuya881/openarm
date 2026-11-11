export function validatePositions(names,positions){if(!Array.isArray(names)||!Array.isArray(positions)||names.length!==positions.length||!names.length)throw Error("关节状态数据不完整");const result={};names.forEach((n,i)=>{if(typeof n!=="string"||!Number.isFinite(positions[i]))throw Error("关节状态含无效值");result[n]=positions[i]});return result;}
export function startChanged(start,current,tolerance=0.025){return Object.keys(start).some(n=>!Number.isFinite(current[n])||Math.abs(start[n]-current[n])>tolerance);}
export function targetsAfterExecution(targets,trajectory){
 const jt=trajectory?.joint_trajectory,end=jt?.points?.at(-1)?.positions;
 if(!end||end.length!==jt.joint_names.length||end.some(v=>!Number.isFinite(v)))throw Error('执行目标不完整，请显式同步当前姿态');
 return {...targets,...Object.fromEntries(jt.joint_names.map((name,i)=>[name,end[i]]))};
}
// Only synchronized angular goals receive this boundary correction. Measurements
// and trajectory start states stay untouched; explicit targets remain strict.
export function jointTargetsFromFeedback(actual,names,limits){
 const target={...actual};
 for(const name of names){
  const value=actual[name],limit=limits[name];
  if(!Number.isFinite(value)||!limit)continue;
  const bounded=Math.max(limit.lower,Math.min(limit.upper,value));
  if(Math.abs(bounded-value)<=.001)target[name]=bounded;
 }
 return target;
}
export function buildJointConstraints(target,names,limits){return {name:"网页关节目标",joint_constraints:names.map(name=>{const v=target[name];const l=limits[name];if(!Number.isFinite(v)||!l||v<l.lower-1e-8||v>l.upper+1e-8)throw Error("目标超出关节限位："+name);return {joint_name:name,position:v,tolerance_above:0.005,tolerance_below:0.005,weight:1}})};}
export function buildPoseConstraints(link,xyz,quaternion){if(xyz.some(v=>!Number.isFinite(v)))throw Error("XYZ 必须是有效数字");return {name:"网页夹爪目标",position_constraints:[{header:{frame_id:"world"},link_name:link,target_point_offset:{x:0,y:0,z:0},constraint_region:{primitives:[{type:1,dimensions:[0.002,0.002,0.002]}],primitive_poses:[{position:{x:xyz[0],y:xyz[1],z:xyz[2]},orientation:{x:0,y:0,z:0,w:1}}]},weight:1}],orientation_constraints:[{header:{frame_id:"world"},link_name:link,orientation:quaternion,absolute_x_axis_tolerance:0.03,absolute_y_axis_tolerance:0.03,absolute_z_axis_tolerance:0.03,weight:1}]};}
export function planRequest(group,state,constraints,speed){return {motion_plan_request:{group_name:group,num_planning_attempts:5,allowed_planning_time:5,max_velocity_scaling_factor:speed,max_acceleration_scaling_factor:speed,workspace_parameters:{header:{frame_id:"world"},min_corner:{x:-2,y:-2,z:-0.1},max_corner:{x:2,y:2,z:2.5}},start_state:{joint_state:{name:Object.keys(state),position:Object.values(state)},is_diff:false},goal_constraints:[constraints]}};}
