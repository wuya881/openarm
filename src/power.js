export function canMove(state,arm,age){return !!(state?.ready&&(state.mode==="mock"||(state.mode==="real"&&state.features?.trajectory?.[arm]===true))&&!state.busy&&!state.latched_error&&age<2500&&state.arms?.[arm]?.state==="on");}
export function canPower(state,arm,on,age){return !!(state?.ready&&(state.mode==="mock"||(state.mode==="real"&&state.features?.power===true))&&!state.latched_error&&age<2500&&(!state.busy||(!on&&state.owner==="motion"&&!["accepted","stopping"].includes(state.operation?.stage)))&&state.arms?.[arm]?.state===(on?"off":"on"));}
export function stateLabel(state,mode="mock"){return (mode==="real"?{on:"ROS 控制器已激活",off:"ROS 控制器未激活",fault:"状态异常"}:{on:"模拟已上电",off:"模拟已下电",fault:"状态异常"})[state]??"状态未知";}
const stages={accepted:"请求已接收",stopping:"停止 MoveIt 轨迹",waiting_stationary:"缓冲：连续检查静止",deactivating_controllers:"停用关节与夹爪控制器",verifying_stationary:"缓冲：再次核实静止",deactivating_hardware:"虚拟硬件失能",activating_hardware:"虚拟硬件激活",activating_controllers:"恢复当前位置控制",verifying_hold:"缓冲：确认姿态稳定",done:"ROS 状态核验完成",fault:"切换未完成"};
const realStages={accepted:"请求已接收",stopping:"停止 MoveIt 轨迹",waiting_stationary:"等待该臂停稳",recording:"记录当前位置",homing:"规划受控回到零位",verifying_home:"等待回到零位并停稳",deactivating_controllers:"停用关节与夹爪控制器",verifying_off:"断电前再次核实静止",deactivating_hardware:"给机械臂断电",activating_hardware:"给机械臂通电（官方驱动同时回零）",waiting_home:"等待回到零位并停稳",activating_controllers:"恢复关节控制",verifying_ready:"确认姿态稳定",done:"ROS 状态核验完成",fault:"切换未完成"};
export function stageLabel(mode,stage){return (mode==="real"?realStages:stages)[stage]??stage;}
export function powerCopy(state,arm,on){
 const side=arm==="left"?"左":"右";
 const title=`${side}臂 · ${state?.mode==='real'?(on?'上电并回零':'归零后失能'):(on?'模拟上电':'模拟下电')}`;
 if(state?.mode!=="real")return on?{title,body:`确认模拟上电${side}臂及夹爪？控制端先停止冲突轨迹并激活虚拟硬件，本版本只操作虚拟硬件。`,okLabel:"确认上电"}:{title,body:`确认模拟下电${side}臂及夹爪？控制端先停止 MoveIt 轨迹、持续核实静止，再失能。另一臂当前运动也可能被停止。实机失能可能失去支撑力矩，本版本只操作虚拟硬件。`,okLabel:"确认下电"};
 if(!on)return {title,body:`下电${side}臂：先停止 MoveIt 轨迹、持续核实静止，再规划回到零位，最后停用控制器并让电机失能。失能后该臂立即失去保持力矩，可能在重力下掉落，请先托住/支撑该臂。另一臂当前运动也可能被停止。此操作不代表切断 24V，不代替硬件急停。${offlineWarning(state,arm)}`,okLabel:"确认归零后失能"};
 if(state.arms?.[arm]?.at_zero!==true)return {title,body:`上电${side}臂：该臂不在零位，激活后官方驱动会立即把它拉回零位（约 2 秒，且不避障），然后停在零位。请先检查回零范围。本版本不再自动回到下电前的位置，需要时请用规划面板按当前姿态手动走过去。另一臂当前运动也可能被停止。${offlineWarning(state,arm)}`,okLabel:"确认上电并回零"};
 return {title,body:`上电${side}臂：激活后官方驱动仍会自动回零，再核验停稳，然后停在零位。驱动回零不经过 MoveIt 避障。本版本不再自动回到下电前的位置，需要时请用规划面板按当前姿态手动走过去。另一臂当前运动也可能被停止。${offlineWarning(state,arm)}`,okLabel:"确认上电并回零"};
}
export class PowerPanel {
 constructor(ros,getSide,onChange,log,getMotion=()=>"unknown",isVerified=()=>true){this.ros=ros;this.getSide=getSide;this.onChange=onChange;this.log=log;this.getMotion=getMotion;this.isVerified=isVerified;this.state=null;this.received=0;this.pending=false;this.epoch=0;this.revision=0;this.refreshSequence=0;this.lastOperation="";this.lastState="";this.confirmArm=null;this.confirmOn=null;this.$=id=>document.getElementById(id);
  this.$("power-on").onclick=()=>this.state?.mode==="real"?this.openConfirm(true):this.request(true);this.$("power-off").onclick=()=>this.openConfirm(false);
  this.$("power-confirm-ok").onclick=()=>{const arm=this.confirmArm,on=this.confirmOn;this.hideConfirm();if(arm)this.request(on!==false,arm);};this.$("power-confirm-cancel").onclick=()=>{this.hideConfirm();this.log("已取消操作确认");};this.$("power-refresh").onclick=()=>this.refresh();
 }
 hideConfirm(){this.$("power-confirm").hidden=true;this.confirmArm=null;this.confirmOn=null;}
 openConfirm(on){this.confirmArm=this.getSide();this.confirmOn=on;const copy=powerCopy(this.state,this.confirmArm,on);this.$("power-confirm-title").textContent=copy.title;this.$("power-confirm-text").textContent=copy.body;this.$("power-confirm-ok").textContent=copy.okLabel;this.$("power-confirm").dataset.action=on?'on':'off';this.$("power-confirm").hidden=false;this.render();}
 get age(){return Date.now()-this.received;}
 get ready(){return this.age<2500&&this.state?.ready&&["mock","real"].includes(this.state.mode);}
 canMove(arm){return this.isVerified()&&canMove(this.state,arm,this.age)&&!this.pending;}
 async connect(){this.ros.subscribe("/openarm_web/status","std_msgs/msg/String",100);await this.refresh();}
 disconnect(){this.epoch++;this.revision++;this.state=null;this.received=0;this.pending=false;this.hideConfirm();this.render();}
 async refresh(){
  const epoch=this.epoch,revision=this.revision,request=++this.refreshSequence;
  const current=()=>epoch===this.epoch&&revision===this.revision&&request===this.refreshSequence;
  try{const response=await this.ros.call("/openarm_web/get_status",{},4000);if(!current())return;if(!response.success)throw Error(response.message);this.update(JSON.parse(response.message));}
  catch(e){if(!current())return;this.state=null;this.received=0;this.render();this.onChange(false);}
 }
 handle(d){if(d.op==="publish"&&d.topic==="/openarm_web/status"){try{this.update(JSON.parse(d.msg.data));}catch{this.disconnect();}}}
 update(state){if(!["mock","real"].includes(state.mode)){this.disconnect();return;}this.revision++;this.state=state;this.received=Date.now();const op=state.operation,key=op?`${op.id}:${op.stage}:${op.error??""}`:"";if(key&&key!==this.lastOperation){this.log(`${op.arm==="left"?"左":"右"}臂 ${stageLabel(this.state?.mode,op.stage)}${op.error?"："+op.error:""}`);this.lastOperation=key;}const current=JSON.stringify([state.session,state.mode,state.generation,state.busy,state.arms?.left?.state,state.arms?.right?.state,op?.id]);const changed=this.lastState!==current;this.lastState=current;this.render();this.onChange(changed);}
 render(){
  const valid=this.ready,arm=this.getSide(),armLabel=arm==="left"?"左臂":"右臂";
  const observed=this.ros.connected&&this.age<2500&&(this.state?.state_fresh??this.ready)===true;
  const real=this.state?.mode==='real',mock=this.state?.mode==='mock';
  this.$('power-details-label').textContent=real?'实机 · 双臂 ROS 状态':mock?'虚拟硬件 · 缓冲流程与双臂状态':'等待协调服务状态';
  this.$('power-on-title').textContent=real?'上电并回零':mock?'模拟上电':'上电';
  this.$('power-off-title').textContent=real?'归零后失能':mock?'模拟下电':'下电';
  this.$('power-runbook').hidden=!real&&!mock;
  this.$('power-on-path').textContent=real?'驱动自动回零，再核验停稳':'激活模拟控制，保持当前位置';
  this.$('power-off-path').textContent=real?'停止运动，规划归零后失能':'停止运动，停稳后模拟失能';
  this.$('power-boundary').hidden=!real;
  this.$('power-boundary').textContent='上电回零不经 MoveIt 避障；失能后需支撑机械臂。24V 与抱闸未提供反馈，网页操作不代替硬件急停。';
  for(const side of ["left","right"]){
   const state=observed?this.state.arms?.[side]?.state:undefined;
   this.$("power-state-"+side).textContent=stateLabel(state,this.state?.mode);
   this.$("power-lamp-"+side).dataset.state=state??"unknown";
  }
  const servo=observed?this.state.arms?.[arm]?.state:undefined;
  this.$("power-current").textContent=armLabel+" · "+({on:"SERVO ON",off:"SERVO OFF",fault:"FAULT"}[servo]??"状态未知");
  this.$("power-on-label").textContent=armLabel+(real?' · 回零后停稳':mock?' · 保持当前位置':' · 等待连接');
  this.$("power-off-label").textContent=armLabel+(real?' · 归零后失能':mock?' · 停稳后失能':' · 等待连接');
  this.indicator("servo",servo??"unknown",{on:"已使能",off:"已失能",fault:"异常"}[servo]??"未知");
  this.indicator("brake","unknown","未接入");
  const moving=valid&&this.ros.connected?this.getMotion():"unknown";
  this.indicator("moving",moving,{moving:"运动中",stopped:"静止"}[moving]??"未知");
  const op=this.state?.operation;
  if(valid)this.$("power-phase").textContent=this.state.latched_error?"控制故障："+this.state.latched_error:op?`${op.arm==="left"?"左":"右"}臂 · ${stageLabel(this.state?.mode,op.stage)}${op.error?"："+op.error:""}`:"ROS 状态已核实 · 仅虚拟硬件";
  else this.$("power-phase").textContent=this.state?.error?"ROS 状态未就绪："+this.state.error:"等待 Ubuntu 协调服务 · 仅虚拟硬件";
  if(this.state?.mode==='real'){
   this.$('power-phase').textContent=this.state.latched_error?'控制故障：'+this.state.latched_error:!valid?(this.state.error||'等待新鲜实机状态'):op?`${op.arm==='left'?'左':'右'}臂 · ${stageLabel('real',op.stage)}${op.error?'：'+op.error:''}`:this.state.features?.power===true?'官方实机控制器 · 上下电可用':'官方实机控制器 · 网页上下电未开放';
   this.$('power-current').textContent=armLabel+' · '+({on:'控制已激活',off:'控制未激活',fault:'状态异常'}[servo]??'状态待核实');
   this.indicator('servo',servo??'unknown',{on:'ROS 已激活',off:'ROS 未激活',fault:'异常'}[servo]??'未知');
  }
  const desc=this.$("power-description");
  if(desc&&this.state?.mode==="real"){if(desc.dataset.base===undefined)desc.dataset.base=desc.textContent;desc.textContent=this.isVerified()?desc.dataset.base+(valid?offlineWarning(this.state,arm):""):'仅显示协调服务上报的 ROS 状态；运动核验未通过，上下电与运动暂锁定。';}
  if(valid&&!this.isVerified()&&!this.state.latched_error&&!op)this.$('power-phase').textContent='协调状态已读取 · 运动核验未通过';
  this.$("power-on").disabled=!this.isVerified()||this.pending||!canPower(this.state,arm,true,this.age);
  this.$("power-off").disabled=!this.isVerified()||this.pending||!canPower(this.state,arm,false,this.age);
  this.$("power-refresh").disabled=!this.ros.connected||this.pending;
  this.$("power-confirm-ok").disabled=!this.isVerified()||this.pending||!canPower(this.state,this.confirmArm,this.confirmOn,this.age);
  this.$('power-availability').textContent=powerAvailability(this,arm);
  this.$('power-feedback').dataset.state=!this.ros.connected||this.age>=2500?'unknown':this.state?.latched_error?'fault':this.pending||this.state?.busy?'working':op?.error||op?.stage==='fault'?'warning':valid?'ready':'unknown';
 }
 indicator(name,state,label){const element=this.$("power-"+name);element.dataset.state=state;element.querySelector("em").textContent=label;}
 async request(on,arm=this.getSide()){if(!this.isVerified()||this.pending||!canPower(this.state,arm,on,this.age))return;const epoch=this.epoch,service=`/openarm_web/${arm}_${on?"enable":"disable"}`;this.pending=true;this.render();this.onChange(true);try{this.log(`发送${arm==="left"?"左":"右"}臂${on?"上":"下"}电请求：${service}`);const response=await this.ros.call(service,{},4000);if(epoch!==this.epoch)return;if(!response.success)throw Error(response.message);this.log(`${arm==="left"?"左":"右"}臂${this.state?.mode==="real"?"实机":"模拟"}${on?"上":"下"}电请求已接收：${service}；操作 ${response.message}；等待 ROS 核验`);await this.refresh();}catch(e){if(epoch!==this.epoch)return;this.log(e.message+"；请求结果须重新读取 ROS 状态，不自动重试");await this.refresh();}finally{if(epoch===this.epoch){this.pending=false;this.render();this.onChange(false);}}}
}

function powerAvailability(panel,arm){
 const state=panel.state,side=arm==='left'?'左臂':'右臂';
 if(!panel.ros.connected)return '先连接 ROS，再读取所选臂的控制状态。';
 if(!state)return '等待协调服务返回状态；可点击标题栏刷新。';
 if(panel.age>=2500)return '状态已过期，操作已锁定；请刷新并核实 ROS 反馈。';
 if(state.latched_error)return '故障已锁存，操作已锁定；请先在 ROS 端核实原因。';
 if(!state.ready)return '协调服务尚未就绪，暂不能操作。';
 if(!panel.isVerified())return '协调服务已连接，运动核验未通过；上下电与运动暂锁定。';
 if(state.mode==='real'&&state.features?.power!==true)return '当前协调服务未开放网页上下电。';
 if(panel.pending)return '请求正在确认，请等待 ROS 返回结果。';
 if(state.busy){
  if(canPower(state,arm,false,panel.age))return '正在执行运动；下电请求会先停止轨迹，再进入停机流程。';
  return '其他操作正在进行，完成后才能继续上下电。';
 }
 if(canPower(state,arm,true,panel.age))return side+'当前未激活，可上电'+(state.mode==='real'?'并回零。':'。');
 if(canPower(state,arm,false,panel.age))return side+'当前已激活，可'+(state.mode==='real'?'归零后失能。':'模拟下电。');
 return side+'状态待核实，暂不能上下电。';
}

// pass 23 / D13 + D25（按臂放行）：另一臂不是 'on' 时，碰撞检查看到的断电臂姿态是假的（反馈冻结、臂还可被推动）
// ⇒ 实机上下电文案末尾追加警示。状态载荷没带 arms 时返回空串：未知状态下不乱报，报了会让人以为知道另一臂的真实情况。
function offlineWarning(state,arm){if(!state?.arms)return "";const other=arm==="left"?"right":"left";return state.arms[other]?.state!=="on"?"另一臂处于断电状态，姿态不可信，本次运动的碰撞检查不可靠。":"";}
