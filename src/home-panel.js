import {HomeSequence,homeTargets,homeArms} from './home.js';
import {buildJointConstraints,planRequest,startChanged} from './motion.js';
import {Cancellation,executionOutcome} from './execution.js';

const labels={checking:'正在核实双臂状态', 'planning-left':'正在规划左臂归位', 'executing-left':'左臂归位中', 'planning-right':'正在规划右臂归位', 'executing-right':'右臂归位中',stopping:'正在停止归位',done:'双臂已回到启动姿态',cancelled:'双臂归位已取消',failed:'归位未完成'};
export class HomePanel{
 constructor(ros,options){
  this.ros=ros;this.options=options;this.targets=null;this.execution=null;this.pending=null;this.activeArms=['left','right'];this.confirmArms=null;this.$=id=>document.getElementById(id);
  this.cancellation=new Cancellation(id=>{
   ros.send({op:'cancel_action_goal',id,action:'/openarm_web/execute_trajectory'});
   if(options.power.state?.mode==='mock')ros.send({op:'publish',topic:'/trajectory_execution_event',msg:{data:'stop'}});
  });
  this.sequence=new HomeSequence({getContext:()=>this.context(),plan:(...args)=>this.plan(...args),execute:plan=>this.execute(plan),stop:()=>{if(this.execution)this.cancellation.request();},changed:()=>{this.render();options.onChange();}});
  this.$('return-home').onclick=()=>this.openConfirm(['left','right']);
  for(const arm of ['left','right'])this.$(`return-home-${arm}`).onclick=()=>this.openConfirm([arm]);
  this.$('home-dismiss').onclick=()=>this.dismiss();
  this.$('home-confirm').addEventListener('close',()=>{this.confirmArms=null;});
  this.$('home-confirm-start').onclick=()=>{
   if(!this.confirmArms||!this.canStart(this.confirmArms))return;
   this.activeArms=[...this.confirmArms];this.confirmArms=null;
   this.$('home-confirm').close();
   this.sequence.run({...this.targets},this.activeArms).then(()=>options.log(this.label('done'))).catch(error=>options.log(error.message)).finally(()=>options.onFinished());
  };
  this.$('home-stop').onclick=()=>this.sequence.cancel();
  window.addEventListener('pagehide',()=>{if(this.running)this.sequence.cancel();});
 }
 get running(){return this.sequence.running;}
 label(phase){return (labels[phase]||'').replaceAll('双臂',this.activeArms?.length===1?(this.activeArms[0]==='left'?'左臂':'右臂'):'双臂');}
 dismiss(){this.confirmArms=null;this.$('home-confirm').close();}
 openConfirm(arms){
  if(!this.canStart(arms))return;
  this.confirmArms=homeArms(arms);
  const side=arms.length===2?'双臂':arms[0]==='left'?'左臂':'右臂';
  this.$('home-confirm-title').textContent=`${side}回到启动姿态`;
  const other=arms.length===1?(arms[0]==='left'?'right':'left'):null;
  const warning=other&&this.options.power.state?.mode==='real'&&this.options.power.state.arms?.[other]?.state!=='on'?'另一臂已断电，姿态不可信，碰撞检查不可靠。':'';
  this.$('home-confirm-description').textContent=(arms.length===2?'左臂、右臂将依次规划返回官方 home 姿态。':`仅${side}将规划返回官方 home 姿态，另一臂不发送运动命令。`)+'夹爪开合保持不变，归位速度为 10%，失败即停止后续动作。'+warning;
  this.$('home-confirm').showModal();this.render();
 }
 configure(semantic,limits){
  this.limits=limits;
  try{
   const doc=new DOMParser().parseFromString(semantic,'application/xml');
   const states=[...doc.documentElement.children].filter(e=>e.tagName==='group_state').map(e=>({group:e.getAttribute('group'),name:e.getAttribute('name'),joints:[...e.children].filter(j=>j.tagName==='joint').map(j=>({name:j.getAttribute('name'),value:j.getAttribute('value')}))}));
   this.targets=homeTargets(states,limits);
  }catch{this.targets=null;}
  this.render();
 }
 enabled(){return this.options.power.state?.mode!=='real'||this.options.power.state?.features?.home===true;}
 canStart(arms=['left','right']){try{arms=homeArms(arms);}catch{return false;}return !!(this.enabled()&&this.targets&&this.ros.connected&&this.options.isVerified()&&this.options.isFresh()&&!this.options.isBusy()&&!this.running&&arms.every(arm=>this.options.power.canMove(arm)));}
 async context(){
  await this.options.power.refresh();
  const state=this.options.power.state;
  return {ready:!!(this.enabled()&&this.targets&&this.ros.connected&&this.options.isVerified()&&this.options.isFresh()&&!this.options.isBusy()&&(this.activeArms??['left','right']).every(arm=>this.options.power.canMove(arm))),session:state?.session,generation:state?.generation,actual:{...this.options.getActual()}};
 }
 async plan(arm,targets,context){
  this.options.log(labels[`planning-${arm}`]);
  const names=Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`);
  const service=this.options.power.state?.mode==='real'?'/openarm_web/plan_kinematic_path':'/plan_kinematic_path';
  const response=await this.ros.call(service,planRequest(`${arm}_arm`,context.actual,buildJointConstraints(targets,names,this.limits),.1),25000);
  const result=response.motion_plan_response;
  if(result?.error_code?.val!==1||!result.trajectory?.joint_trajectory?.points?.length)throw Error('归位规划失败，另一臂不会继续运动');
  const selected={trajectory:result.trajectory,start:context.actual,side:arm,session:context.session,generation:context.generation};
  this.options.onPreview(selected);
  return selected;
 }
 async execute(plan){
  await this.options.verify();
  const context=await this.context();
  if(this.sequence.cancelled)throw Error('归位已取消');
  if(!context.ready||context.session!==plan.session||context.generation!==plan.generation||startChanged(plan.start,context.actual))throw Error('归位路径已过期，停止执行');
  this.execution=`home-${Date.now()}`;this.cancellation.begin(this.execution);
  this.options.log(labels[`executing-${plan.side}`]);
  return new Promise((resolve,reject)=>{
   this.pending={resolve,reject};
   try{this.ros.send({op:'send_action_goal',id:this.execution,action:'/openarm_web/execute_trajectory',action_type:'moveit_msgs/action/ExecuteTrajectory',args:{trajectory:plan.trajectory},feedback:true});}
   catch(error){this.finish(error);}
  });
 }
 finish(error){
  const pending=this.pending;this.pending=null;this.execution=null;this.cancellation.finish();
  if(error)pending?.reject(error);else pending?.resolve();
 }
 handle(message){
  if(message.id!==this.execution||!this.execution)return;
  if(message.op==='action_feedback')this.cancellation.retry(message.id);
  if(message.op==='status'&&message.level==='error')this.finish(Error(message.msg||'归位执行结果未知，请核实 ROS'));
  if(message.op==='action_result'){
   const outcome=executionOutcome(message);
   this.finish(outcome==='success'?null:Error(outcome==='canceled'?'归位已取消':'归位执行未成功，后续动作不会继续'));
  }
 }
 disconnect(){this.dismiss();if(this.running)this.sequence.cancel();this.finish(Error('ROS 断开，归位结果须在 ROS 核实'));this.targets=null;this.render();}
 render(){
  this.$('return-home').disabled=!this.canStart();
  this.$('return-home').title=this.targets?'双臂依次回到官方启动姿态':'等待官方启动姿态和双臂 ROS 状态';
  for(const arm of ['left','right'])this.$(`return-home-${arm}`).disabled=!this.canStart([arm]);
  this.$('home-confirm-start').disabled=!this.confirmArms||!this.canStart(this.confirmArms);
  this.$('home-progress').hidden=this.sequence.phase==='idle';
  this.$('home-phase').textContent=this.label(this.sequence.phase);
  this.$('home-stop').hidden=!this.running;this.$('home-stop').disabled=this.sequence.cancelled;
  if(this.execution&&this.ros.connected)this.cancellation.retry(this.execution);
 }
}
