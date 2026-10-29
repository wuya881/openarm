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
 }
 return targets;
}

export class HomeSequence{
 constructor({getContext,plan,execute,stop,changed=()=>{}}){Object.assign(this,{getContext,plan,execute,stop,changed});this.running=false;this.cancelled=false;this.phase='idle';}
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
  this.running=true;this.cancelled=false;this.setPhase('checking');
  try{
   const initial=await this.checked(),baseline={session:initial.session,generation:initial.generation};
   for(const arm of selected){
    const context=await this.checked(baseline),names=armNames(arm);
    if(names.some(name=>!Number.isFinite(context.actual[name])||!Number.isFinite(targets[name])))throw Error('归位需要所选臂的完整反馈和目标');
    if(names.every(name=>Math.abs(context.actual[name]-targets[name])<.01))continue;
    this.setPhase(`planning-${arm}`);
    const plan=await this.plan(arm,targets,context);
    await this.checked(baseline);
    this.setPhase(`executing-${arm}`);
    await this.execute(plan);
   }
   await this.checked(baseline);this.setPhase('done');
  }catch(error){this.setPhase(this.cancelled?'cancelled':'failed');throw error;}
  finally{this.running=false;this.changed();}
 }
}
