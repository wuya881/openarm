import {CartesianTarget} from './cartesian-target.js';
import {jogKeys} from './ros-jog-state.js';

const $=id=>document.getElementById(id);
const phases={idle:'等待设置目标',editing:'正在调整整臂虚影',draft:'虚影已就绪 · 请点击规划',planning:'正在计算路径',planned:'路径已就绪 · 待确认执行',error:'规划未成功 · 虚影已保留'};

export class CartesianTargetPanel {
 constructor(options){
  this.options=options;
  this.session=new CartesianTarget({...options,changed:()=>{this.render();options.onChange();}});
  this.bind();this.render();
  this.timer=setInterval(()=>{this.session.tick();this.render();},50);
 }
 get locked(){return this.session.locked;}
 inJogMode(){return this.options.mode?.()!=='numeric';}
 keyboardScope(){const active=document.activeElement;return $('ros-motion').contains(active)&&!$('motion-numeric').contains(active);}
 reset(reason='',invalidate=true){this.session.reset(reason,invalidate);}
 stop(reason){this.reset(reason);}
 queueArm(){if(this.session.goal)this.reset('已切换手臂，虚拟目标已清除');return false;}
 connect(){}
 handle(){}
 disconnect(){this.reset('ROS 已断开，虚拟目标已清除');}
 bind(){
  const panel=$('ros-motion');
  panel.addEventListener('pointerdown',event=>{
   const button=event.target.closest('[data-ros-jog]');
   if(!button||button.disabled||event.button!==0)return;
   event.preventDefault();panel.focus({preventScroll:true});button.setPointerCapture(event.pointerId);
   this.session.press('pointer:'+event.pointerId,button.dataset.rosJog);
  });
  panel.addEventListener('pointerup',event=>this.session.release('pointer:'+event.pointerId));
  for(const type of ['pointercancel','lostpointercapture'])panel.addEventListener(type,()=>{
   if(this.locked)this.reset('目标调整已取消');
  });
  panel.addEventListener('focusout',event=>{
   if(this.locked&&!panel.contains(event.relatedTarget))this.reset('目标调整已取消');
  });
  document.addEventListener('keydown',event=>{
   if(event.key==='Escape'&&this.session.goal&&!this.options.isExecuting()){event.preventDefault();this.reset('虚拟目标已清除');return;}
   if(!this.inJogMode()||!this.keyboardScope()||event.ctrlKey||event.metaKey||event.altKey||event.target.closest('input,textarea,select,[contenteditable]'))return;
   if(jogKeys[event.key]){event.preventDefault();if(!event.repeat)this.session.press(event.key,event.key);}
  });
  document.addEventListener('keyup',event=>{if(jogKeys[event.key])this.session.release(event.key);});
  window.addEventListener('blur',()=>{if(this.locked)this.reset('窗口失焦，目标调整已取消');});
  document.addEventListener('visibilitychange',()=>{if(document.hidden&&this.locked)this.reset('页面隐藏，目标调整已取消');});
  $('jog-focus').onclick=()=>panel.focus({preventScroll:true});
  $('jog-reset').onclick=()=>this.reset('虚拟目标已重置');
  $('jog-plan').onclick=()=>this.session.requestPlan();
  for(const button of document.querySelectorAll('[data-ros-rate]'))button.onclick=()=>{
   if(this.locked||this.session.phase==='planning')return;
   this.session.speed=Number(button.dataset.rosRate);this.render();
  };
 }
 render(){
  const session=this.session,context=this.options.context(),inMode=this.inJogMode(),ready=context.ready&&!this.options.isBusy()&&inMode;
  $('jog-arm').textContent=(context.arm==='left'?'左臂':'右臂')+' · world';
  $('jog-keyboard').textContent=this.keyboardScope()?'键盘已启用':'键盘未启用';
  $('jog-phase').textContent=!inMode?'点动已锁定 · 当前为关节 / XYZ 模式':this.options.isExecuting()?'路径执行中':session.phase==='planning'?phases.planning:!context.ready?'等待 ROS 就绪':phases[session.phase];
  $('jog-phase').dataset.phase=session.phase;
  $('motion-jog').setAttribute('aria-busy',String(session.phase==='planning'));
  $('jog-reason').textContent=session.reason||(['editing','draft'].includes(session.phase)?this.previewStatus??'':'');
  $('jog-target-rate').textContent=[...document.querySelectorAll('[data-ros-rate]')].find(button=>Number(button.dataset.rosRate)===session.speed)?.textContent.trim()??'—';
  const goal=session.goal;
  $('jog-offset').textContent=goal?`${(Math.hypot(...goal.position.map((v,i)=>v-session.anchor.position[i]))*1000).toFixed(1)} mm`:'0.0 mm';
  $('jog-target').textContent=goal?goal.position.map((v,i)=>`${'XYZ'[i]} ${(v*1000).toFixed(1)}`).join('  '):'—';
  $('jog-reset').disabled=!goal||this.options.isExecuting()||!inMode;
  $('jog-plan').disabled=!ready||!session.canPlan;
  $('jog-focus').disabled=!ready||session.phase==='planning';
  for(const button of document.querySelectorAll('[data-ros-jog]')){
   button.disabled=!ready||session.phase==='planning';
   button.dataset.held=String([...session.held.values()].includes(button.dataset.rosJog));
  }
  for(const button of document.querySelectorAll('[data-ros-rate]')){
   button.disabled=this.locked||session.phase==='planning'||this.options.isBusy()||!inMode;
   const selected=Number(button.dataset.rosRate)===session.speed;
   button.classList.toggle('selected',selected);button.setAttribute('aria-pressed',String(selected));
  }
 }
}
