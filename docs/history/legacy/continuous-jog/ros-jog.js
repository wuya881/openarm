import {JogSession,jogKeys} from '../../../../src/ros-jog-state.js';
import {jogSpeedDisplay} from './jog-speed.js';
const $=id=>document.getElementById(id);
const servoStates={0:'正常',1:'接近奇异位形，减速',2:'奇异位形，停止',3:'接近碰撞，减速',4:'碰撞风险，停止',5:'接近关节限位，停止',6:'正在离开奇异位形'};

export class RosJogPanel {
 constructor(ros,{getSide,getPower,getFresh,isVerified,isBusy,onChange,onFinished,switchArm,log}){
  Object.assign(this,{ros,getSide,getPower,getFresh,isVerified,isBusy,onChange,onFinished,switchArm,log});
  this.state=null;this.received=0;this.pendingArm=null;this.needsSync=false;
  this.session=new JogSession({
   start:async()=>{
    const response=await ros.call(`/openarm_web/${getSide()}_jog_start`,{},12000);
    if(!response.success){
     let result;try{result=JSON.parse(response.message);}catch{}
     const error=Error(result?.reason||response.message);error.rejected=result?.outcome==='rejected';throw error;
    }
    const lease=JSON.parse(response.message);
    if(!lease.token||lease.arm!==getSide())throw Error('点动会话返回无效');
    this.log('ROS 点动会话已建立');return lease;
   },
   send:data=>ros.send({op:'publish',topic:'/openarm_web/jog_command',msg:{data:JSON.stringify(data)}}),
   stop:()=>ros.connected?ros.call('/openarm_web/jog_stop',{},4000):Promise.resolve(),
   allowed:()=>this.allowed(),changed:()=>{this.render();onChange();},
   finished:()=>{this.needsSync=true;this.log('ROS 已确认点动停止，等待最新姿态同步目标');this.flushSync();}
  });
  this.bind();this.render();
  this.timer=setInterval(()=>{this.session.server(this.state?.jog,this.freshStatus(),this.authorityStatus());this.session.tick();this.flushSync();this.render();},50);
 }
 get locked(){return this.session.locked}
 freshStatus(){return this.ros.connected&&Date.now()-this.received<700;}
 authorityStatus(){
  const state=this.state;
  return {idle:!!(state?.ready&&!state.busy&&!state.latched_error&&!state.jog?.starting&&state.jog?.phase==='stopped')};
 }
 allowed(){
  const power=this.getPower(),state=power.state,arm=this.getSide();
  if(!this.freshStatus()||!this.isVerified()||!this.getFresh()||this.isBusy()||power.pending||!power.ready||state?.latched_error||state?.arms?.[arm]?.state!=='on'||!state?.jog?.available?.[arm]||this.session.speed>(state.jog.max_speed??.02))return false;
  const lease=this.session.lease;
  // The accepted start reply can precede the status carrying its new token.
  const ownLease=lease&&state.session===lease.session&&state.generation===lease.generation&&(state.jog?.token===lease.token||state.jog?.starting===true);
  return !state.busy||(state.owner==='motion'&&this.session.locked&&(!lease||ownLease));
 }
 connect(){this.ros.send({op:'advertise',topic:'/openarm_web/jog_command',type:'std_msgs/msg/String'});}
 handle(message){
  if(message.op==='publish'&&message.topic==='/openarm_web/status'){
   try{
    this.state=JSON.parse(message.msg.data);this.received=Date.now();
    if(this.session.speed>(this.state.jog?.max_speed??.02)){this.stop('服务速度档位已变化');this.session.speed=.005;}
    this.session.server(this.state.jog,true,this.authorityStatus());this.render();
   }catch{}
  }
 }
 disconnect(){this.session.stop('ROS 已断开，停止结果待核实');this.state=null;this.received=0;this.pendingArm=null;this.render();}
 queueArm(arm){if(!this.locked)return false;this.pendingArm=arm;this.session.stop('切换手臂前停止');return true;}
 flushSync(){
  if(!this.needsSync||!this.getFresh()||!this.freshStatus())return;
  this.needsSync=false;this.onFinished();
  if(this.pendingArm){const arm=this.pendingArm;this.pendingArm=null;this.switchArm(arm);}
 }
 stop(reason){this.session.stop(reason)}
 bind(){
  const panel=$('ros-jog');
  panel.addEventListener('focusin',()=>this.render());
  panel.addEventListener('focusout',event=>{if(!panel.contains(event.relatedTarget)){this.stop('离开点动区域');this.render();}});
  panel.addEventListener('pointerdown',event=>{
   const button=event.target.closest('[data-ros-jog]');
   if(!button||button.disabled||event.button!==0)return;
   event.preventDefault();panel.focus({preventScroll:true});button.setPointerCapture(event.pointerId);
   this.session.press('pointer:'+event.pointerId,button.dataset.rosJog);
  });
  for(const type of ['pointerup','pointercancel','lostpointercapture'])panel.addEventListener(type,event=>this.session.release('pointer:'+event.pointerId));
  document.addEventListener('keydown',event=>{
   if(event.key==='Escape'){if(this.locked){event.preventDefault();this.stop('Esc 停止');}return;}
   if(!panel.contains(document.activeElement)||event.ctrlKey||event.metaKey||event.altKey||event.target.closest('input,textarea,select,[contenteditable]'))return;
   if(jogKeys[event.key]){event.preventDefault();if(!event.repeat)this.session.press(event.key);}
   else if(!event.repeat&&['l','r'].includes(event.key.toLowerCase())){event.preventDefault();this.switchArm(event.key.toLowerCase()==='l'?'left':'right');}
  });
  document.addEventListener('keyup',event=>{if(jogKeys[event.key])this.session.release(event.key);});
  window.addEventListener('blur',()=>this.stop('窗口失焦'));
  document.addEventListener('visibilitychange',()=>{if(document.hidden)this.stop('页面隐藏');});
  window.addEventListener('pagehide',()=>this.stop('页面关闭'));
  $('jog-stop').onclick=()=>this.stop('点击停止');
  $('jog-focus').onclick=()=>panel.focus({preventScroll:true});
  for(const button of document.querySelectorAll('[data-ros-rate]'))button.onclick=()=>{
   this.stop('切换点动速度');this.session.speed=Number(button.dataset.rosRate);this.render();
  };
 }
 render(){
  const session=this.session,arm=this.getSide(),remote=this.state?.jog;
  const available=this.allowed(),phase=session.phase;
  $('jog-arm').textContent=(arm==='left'?'左臂':'右臂')+' · world';
  $('jog-keyboard').textContent=$('ros-jog').contains(document.activeElement)?'键盘已启用':'点击启用键盘';
  $('jog-phase').textContent=phase==='unknown'?'停止结果待核实':phase==='stopping'?'停止中，等待 ROS 静止确认':phase==='starting'?'正在建立点动会话…':phase==='active'?'点动中 · 松开减速停止':!this.ros.connected?'连接 ROS 后可点动':this.state?.mode==='real'&&!remote?.available?.[arm]?(remote?.diagnostic||'实机连续点动尚未接入'):!this.state?.features?.cartesian_jog?'请更新 Ubuntu 协调服务':!remote?.available?.[arm]?(remote?.diagnostic||'等待配套 Servo 节点'):!available?'等待使能、新鲜反馈及空闲控制器':'已就绪 · 按住移动，松开停止';
  $('jog-phase').dataset.phase=phase;
  const code=remote?.servo_status;
  $('jog-servo-state').textContent=code===undefined||code===null?'Servo 状态待接入':`Servo：${servoStates[code]??'状态码 '+code}`;
  const speed=jogSpeedDisplay(session.speed,remote,arm,this.freshStatus());
  $('jog-speed-request').textContent=speed.request;
  $('jog-speed-near').textContent=speed.nearLimit;
  $('jog-speed-collision').textContent=speed.collision;
  $('jog-speed-policy').textContent=speed.policy;
  $('jog-speed-policy').dataset.ready=String(this.freshStatus()&&remote?.collision_policy==='cap-50-v1'&&remote.collision_slowdown_limit===.5);
  $('jog-reason').textContent=session.reason||'';
  $('jog-stop').disabled=!this.locked;$('jog-focus').disabled=!available;
  for(const button of document.querySelectorAll('[data-ros-jog]')){
   button.disabled=!available||['stopping','unknown'].includes(phase);
   button.dataset.held=String([...session.held.values()].includes(button.dataset.rosJog));
  }
  for(const button of document.querySelectorAll('[data-ros-rate]')){
   const rate=Number(button.dataset.rosRate);button.disabled=rate>(remote?.max_speed??.02);button.title=`请求速度 ${rate*1000} mm/s`+(button.disabled?'；需要更新 Ubuntu 协调服务':'');
   const selected=Number(button.dataset.rosRate)===session.speed;button.classList.toggle('selected',selected);button.setAttribute('aria-pressed',String(selected));
  }
 }
}
