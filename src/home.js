const armNames=arm=>Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`);

export function homeArms(arms=['left','right']){
 if(!Array.isArray(arms)||!arms.length||arms.length>2||new Set(arms).size!==arms.length||arms.some(arm=>!['left','right'].includes(arm)))throw Error('归位手臂选择无效');
 return [...arms];
}

export function homeTargets(states,limits){
 const targets={};
 for(const arm of ['left','right']){
  const matches=states.filter(state=>state.name==='home'&&state.group===`${arm}_arm`);
  if(matches.length!==1)throw Error('官方配置缺少唯一的双臂 home 姿态');
  const joints=matches[0].joints,names=armNames(arm);
  if(joints.length!==7||new Set(joints.map(j=>j.name)).size!==7)throw Error('启动姿态关节不完整');
  for(const name of names){
   const joint=joints.find(j=>j.name===name),value=joint?.value?.trim(),number=Number(value),limit=limits[name];
   if(!value||!Number.isFinite(number)||!limit||number<limit.lower||number>limit.upper)throw Error('启动姿态超出模型限位或数值无效');
   targets[name]=number;
  }
  targets[gripperName(arm)]=gripperTargets(states,limits,arm).closed;
 }
 return targets;
}

export class HomeSequence{
 constructor({getContext,plan,execute,confirm,restoreGripper,stop,changed=()=>{}}){Object.assign(this,{getContext,plan,execute,confirm,restoreGripper,stop,changed});this.running=false;this.cancelled=false;this.phase='idle';}
 setPhase(phase){this.phase=phase;this.changed();}
 cancel(){if(!this.running)return;this.cancelled=true;this.setPhase('stopping');try{this.stop();}catch{}}
 async checked(baseline){
  const context=await this.getContext();
  if(this.cancelled)throw Error('归位已取消');
  if(!context.ready||!context.session||(baseline&&(context.session!==baseline.session||context.generation!==baseline.generation)))throw Error('归位期间连接、使能状态或控制端已变化');
  return context;
 }
 async run(targets,arms=['left','right']){
  if(this.running)throw Error('正在归位，请等待完成');
  const selected=homeArms(arms);
  targets={...targets};
  this.running=true;this.cancelled=false;this.setPhase('checking');
  try{
   const initial=await this.checked(),baseline={session:initial.session,generation:initial.generation};
   for(const arm of selected){
    const context=await this.checked(baseline),names=armNames(arm);
    if(names.some(name=>!Number.isFinite(context.actual[name])||!Number.isFinite(targets[name])))throw Error('归位需要所选臂的完整反馈和目标');
    if(!names.every(name=>Math.abs(context.actual[name]-targets[name])<.01)){
     this.setPhase(`planning-${arm}`);
     const plan=await this.plan(arm,targets,context);
     await this.checked(baseline);
     this.setPhase(`executing-${arm}`);
     await this.execute(plan);
    }
    await this.checked(baseline);
    this.setPhase(`verifying-${arm}`);
    await this.confirm(arm,targets,baseline);
    await this.checked(baseline);
    await this.restoreGripper(arm,targets,baseline);
   }
   await this.checked(baseline);this.setPhase('done');
  }catch(error){this.setPhase(this.cancelled?'cancelled':'failed');throw error;}
  finally{this.running=false;this.changed();}
 }
}

// Measure arrival separately from action success; never count cached feedback
// as a new measurement or accept a pre-execution sample.
export class HomeArrival{
 constructor(arm,targets,started,includeGripper=false){this.names=armNames(homeArms([arm])[0]);if(includeGripper)this.names.push(gripperName(arm));this.targets={...targets};this.started=started;this.samples={};}
 observe({positions,received},now){
  let result={settled:false,error:-1};
  for(const name of this.names){
   const actual=positions[name],target=this.targets[name],at=received[name];
   if(!Number.isFinite(actual)||!Number.isFinite(target)||!Number.isFinite(at)||at<=this.started||now-at>=500||now<at){this.samples={};return {settled:false,missing:name};}
   const error=Math.abs(actual-target);
   const tolerance=name.includes('finger')?.001:.01;
   if(error/tolerance>(result.ratio??-1))result={settled:false,worst:name,actual,target,error,ratio:error/tolerance};
   let samples=this.samples[name]??[];
   if(error>tolerance||at<(samples.at(-1)?.at??at)||at-(samples.at(-1)?.at??at)>=500)samples=[];
   if(error<=tolerance&&samples.at(-1)?.at!==at)samples.push({at,value:actual});
   while(samples.length>1&&samples[1].at<=at-1000)samples.shift();
   this.samples[name]=samples;
  }
  result.settled=this.names.every(name=>{
   const samples=this.samples[name];
   return samples.length>=3&&samples.at(-1).at-samples[0].at>=1000&&Math.max(...samples.map(s=>s.value))-Math.min(...samples.map(s=>s.value))<=(name.includes('finger')?.0005:.003);
  });
  return result;
 }
}
import {gripperName,gripperTargets} from './gripper.js';
