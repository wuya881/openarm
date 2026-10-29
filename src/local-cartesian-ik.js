import {Quaternion} from 'three';

const namesFor=arm=>Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`);
const rotationWeight=.22;
function quat(value){
 if(!value||![value.x,value.y,value.z,value.w].every(Number.isFinite))throw Error('末端朝向无效');
 const q=new Quaternion(value?.x,value?.y,value?.z,value?.w);
 if(!q.toArray().every(Number.isFinite)||q.length()<1e-8)throw Error('末端朝向无效');
 return q.normalize();
}
function rotationVector(to,from){
 const q=quat(to).multiply(quat(from).invert());
 if(q.w<0)q.set(-q.x,-q.y,-q.z,-q.w);
 const length=Math.hypot(q.x,q.y,q.z),scale=length<1e-10?2:2*Math.atan2(length,q.w)/length;
 return [q.x*scale,q.y*scale,q.z*scale];
}
function residual(goal,pose){
 return [...goal.position.map((v,i)=>v-pose.position[i]),...rotationVector(goal.orientation,pose.orientation).map(v=>v*rotationWeight)];
}
// Positive definite 6 x 6 system used by damped least squares (no dependency or worker RPC).
function solveSystem(matrix,rhs){
 const a=matrix.map((row,i)=>[...row,rhs[i]]),n=rhs.length;
 for(let i=0;i<n;i++){
  let pivot=i;for(let j=i+1;j<n;j++)if(Math.abs(a[j][i])>Math.abs(a[pivot][i]))pivot=j;
  [a[i],a[pivot]]=[a[pivot],a[i]];
  const divisor=a[i][i];if(Math.abs(divisor)<1e-15)throw Error('逆解数值不稳定');
  for(let k=i;k<=n;k++)a[i][k]/=divisor;
  for(let j=0;j<n;j++)if(j!==i){const scale=a[j][i];for(let k=i;k<=n;k++)a[j][k]-=scale*a[i][k];}
 }
 return a.map(row=>row[n]);
}

// Geometric preview only. evaluate uses an invisible clone of the verified official URDF.
// Collision and complete path checks still belong to the separate MoveIt planning step.
export function solveCartesianPreview({arm,goal,seed,anchor,limits,evaluate}){
 if(!['left','right'].includes(arm)||goal?.position?.length!==3||!goal.position.every(Number.isFinite))throw Error('虚拟目标无效');
 quat(goal.orientation);
 const names=namesFor(arm),bounds=names.map(name=>{
  const q=seed[name],a=anchor[name],limit=limits[name];
  if(!Number.isFinite(q)||!Number.isFinite(a)||!Number.isFinite(limit?.lower)||!Number.isFinite(limit?.upper))throw Error('关节反馈或模型限位不完整');
  const lower=Math.max(limit.lower,a-Math.PI/3,q-.18),upper=Math.min(limit.upper,a+Math.PI/3,q+.18);
  if(lower>upper)throw Error('预览姿态超出模型限位');
  return {lower,upper};
 });
 const clamp=(q,i)=>Math.max(bounds[i].lower,Math.min(bounds[i].upper,q));
 function refine(initial){
 let values={...initial};names.forEach((name,i)=>values[name]=clamp(values[name],i));
 let pose=evaluate(values,arm),error=residual(goal,pose),cost=error.reduce((sum,v)=>sum+v*v,0);
 const epsilon=.0001;
 for(let iteration=0;iteration<40;iteration++){
  if(Math.hypot(...error.slice(0,3))<.00005&&Math.hypot(...error.slice(3))/rotationWeight<.001)break;
  const columns=names.map((name,i)=>{
   const step=values[name]+epsilon<=bounds[i].upper?epsilon:-epsilon;
   const shifted=evaluate({...values,[name]:values[name]+step},arm);
   return [...shifted.position.map((v,j)=>(v-pose.position[j])/step),...rotationVector(shifted.orientation,pose.orientation).map(v=>v*rotationWeight/step)];
  });
  // Re-solve with joints fixed when their proposed step points out of an active bound.
  // Clamping only after the solve can otherwise stall a reachable pose at home.
  const fixed=new Set();let delta;
  for(let pass=0;pass<=names.length;pass++){
   const matrix=Array.from({length:6},(_,i)=>Array.from({length:6},(_,j)=>columns.reduce((sum,c,k)=>sum+(fixed.has(k)?0:c[i]*c[j]),0)+(i===j?.000009:0)));
   const direction=solveSystem(matrix,error);
   delta=columns.map((c,k)=>fixed.has(k)?0:c.reduce((sum,v,i)=>sum+v*direction[i],0));
   const blocked=names.map((name,i)=>i).filter(i=>!fixed.has(i)&&
    ((values[names[i]]<=bounds[i].lower+1e-9&&delta[i]<0)||(values[names[i]]>=bounds[i].upper-1e-9&&delta[i]>0)));
   if(!blocked.length)break;
   blocked.forEach(i=>fixed.add(i));
  }
  const scale=Math.min(1,.06/Math.max(1e-10,...delta.map(Math.abs)));
  let accepted=false;
  for(let fraction=scale;fraction>=scale/32;fraction/=2){
   const next={...values};names.forEach((name,i)=>next[name]=clamp(values[name]+delta[i]*fraction,i));
   const nextPose=evaluate(next,arm),nextError=residual(goal,nextPose),nextCost=nextError.reduce((sum,v)=>sum+v*v,0);
   if(nextCost<cost-1e-15){values=next;pose=nextPose;error=nextError;cost=nextCost;accepted=true;break;}
  }
  if(!accepted)break;
 }
 return {values:Object.fromEntries(names.map(name=>[name,values[name]])),cost,
  positionError:Math.hypot(...error.slice(0,3)),orientationError:Math.hypot(...error.slice(3))/rotationWeight};
 }
 let best=refine(seed);
 // At a straight singular pose the useful displacement can be second order.
 // Try two small deterministic bends, keeping the ORIGINAL continuity bounds.
 if(best.positionError>.0005||best.orientationError>.02){
  for(const offset of [-.01,.01]){
   const candidate=refine({...seed,[names[0]]:clamp(seed[names[0]]+offset,0)});
   if(candidate.cost<best.cost)best=candidate;
   if(best.positionError<=.0005&&best.orientationError<=.02)break;
  }
 }
 return best;
}
