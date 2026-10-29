import {directionVector,jogKeys} from './ros-jog-state.js';
import {startChanged} from './motion.js';

// This draft owns no ROS transport or execution callback.
export class CartesianTarget {
 constructor({context,plan,preview,targetChanged=()=>{},invalidate=()=>{},changed=()=>{},now=()=>performance.now()/1000}){
  Object.assign(this,{context,plan,preview,targetChanged,invalidate,changed,now});
  this.held=new Map();this.phase='idle';this.goal=null;this.anchor=null;
  this.speed=.01;this.epoch=0;this.reason='';this.last=0;this.distance=0;this.values=null;
 }
 get locked(){return this.held.size>0;}
 get canPlan(){return !!(this.context().ready&&this.values&&this.goal&&!this.locked&&this.phase!=='planning'&&
  Object.entries(this.values).some(([name,value])=>Math.abs(value-this.anchor.actual[name])>1e-5)&&this.matches(this.context()));}
 matches(context){
  return (context.valid??context.ready)&&this.anchor&&context.arm===this.anchor.arm&&context.session===this.anchor.session&&
   context.generation===this.anchor.generation&&!startChanged(this.anchor.actual,context.actual);
 }
 press(id,key){
  const context=this.context();
  if(!jogKeys[key]||this.held.has(id)||!context.ready||this.phase==='planning')return;
  if(this.goal&&!this.matches(context))this.reset('当前姿态或控制状态已变化');
  if(!this.goal){
   this.anchor={arm:context.arm,session:context.session,generation:context.generation,
    actual:{...context.actual},position:[...context.pose.position]};
   this.goal={position:[...context.pose.position],orientation:{...context.pose.orientation}};
  }
  if(this.locked)this.tick();
  else{
   this.epoch++;this.distance=0;this.last=this.now();this.reason='';
   this.invalidate('虚影目标已变化，请点击“规划虚影位置”。');
  }
  this.held.set(id,key);this.phase='editing';this.accept(this.goal);this.changed();
 }
 accept(goal){
  const result=this.preview(structuredClone(goal));
  if(!result){this.reason='已到当前姿态的可达边界，请反向调整或重置虚影';return false;}
  this.goal=structuredClone(goal);this.values={...result.values};this.reason='';
  this.targetChanged(structuredClone(this.goal));return true;
 }
 move(vector,distance){
  const next=this.goal.position.map((value,i)=>value+vector[i]*distance);
  const offset=next.map((value,i)=>value-this.anchor.position[i]);
  const length=Math.hypot(...offset),scale=length>.3?.3/length:1;
  return this.accept({...this.goal,position:offset.map((value,i)=>this.anchor.position[i]+value*scale)});
 }
 tick(){
  if(this.goal&&!this.matches(this.context()))return this.reset('反馈或控制状态已变化，虚拟目标已清除');
  if(!this.locked)return;
  const now=this.now(),dt=Math.min(.1,Math.max(0,now-this.last));this.last=now;
  const vector=directionVector(this.held.values());
  if(vector.some(Boolean)){this.move(vector,this.speed*dt);this.distance+=this.speed*dt;}
  this.changed();
 }
 release(id){
  if(!this.held.has(id))return;
  this.tick();if(!this.held.has(id))return;
  const vector=directionVector(this.held.values());this.held.delete(id);
  if(this.locked){this.changed();return;}
  if(!vector.some(Boolean)&&this.distance===0)return this.reset('目标未变化');
  if(this.distance<.002&&vector.some(Boolean))this.move(vector,.002-this.distance);
  this.phase='draft';this.changed();
 }
 async requestPlan(){
  if(!this.canPlan)return;
  const epoch=this.epoch;this.phase='planning';this.changed();
  try{
   const result=await this.plan({...structuredClone(this.goal),values:{...this.values}});
   if(epoch!==this.epoch)return;
   if(!this.matches(this.context()))return this.reset('规划期间姿态或控制状态已变化');
   if(!result)throw Error('未得到有效路径，请调整目标');
   this.phase='planned';this.reason='';
  }catch(error){if(epoch===this.epoch){this.phase='error';this.reason=error.message;}}
  finally{this.changed();}
 }
 reset(reason='',invalidate=true){
  this.epoch++;this.held.clear();this.goal=null;this.anchor=null;this.values=null;this.phase='idle';this.reason=reason;
  if(invalidate)this.invalidate(reason||'虚拟目标已清除');
  this.targetChanged(null);this.changed();
 }
}
