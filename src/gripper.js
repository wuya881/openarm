export const gripperName=arm=>{
 if(!['left','right'].includes(arm))throw Error('夹爪手臂无效');
 return `openarm_${arm}_finger_joint1`;
};

export function gripperTargets(states,limits,arm){
 const name=gripperName(arm),limit=limits[name],goals={};
 for(const state of ['open','closed']){
  const matches=states.filter(s=>s.group===`${arm}_gripper`&&s.name===state);
  const joint=matches[0]?.joints?.[0],text=joint?.value?.trim(),value=Number(text);
  if(matches.length!==1||matches[0].joints.length!==1||joint.name!==name||!text||!Number.isFinite(value)||!limit||value<limit.lower||value>limit.upper)throw Error('缺少有效的官方夹爪开合配置');
  goals[state]=value;
 }
 if(goals.open<=goals.closed)throw Error('夹爪开合配置方向无效');
 return goals;
}

export function gripperConstraints(arm,value,limits){
 const name=gripperName(arm),limit=limits[name];
 if(!Number.isFinite(value)||!limit||value<limit.lower||value>limit.upper)throw Error('夹爪目标超出限位');
 return {name:'网页夹爪开合目标',joint_constraints:[{joint_name:name,position:value,tolerance_above:.0001,tolerance_below:.0001,weight:1}]};
}

export function gripperReady(state,arm,measurement){
 return state?.features?.gripper?.[arm]===true&&measurement?.state==='live'&&Number.isFinite(measurement.value);
}
