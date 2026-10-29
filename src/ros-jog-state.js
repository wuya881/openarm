export const jogKeys={ArrowLeft:[-1,0,0],ArrowRight:[1,0,0],ArrowUp:[0,1,0],ArrowDown:[0,-1,0],PageUp:[0,0,1],PageDown:[0,0,-1]};
export function directionVector(keys){
 const vector=[0,0,0];for(const key of keys){const values=jogKeys[key];if(values)values.forEach((value,i)=>vector[i]+=value);}
 const length=Math.hypot(...vector);return vector.map(value=>value/Math.max(1,length));
}

export class JogSession {
 constructor({start,send,stop,allowed,changed=()=>{},finished=()=>{}}){
  Object.assign(this,{startRequest:start,send,stopRequest:stop,allowed,changed,finished});
  this.held=new Map();this.phase='idle';this.lease=null;this.speed=0.005;this.seq=0;this.epoch=0;this.pending=false;this.reason='';
 }
 get locked(){return this.phase!=='idle'}
 vector(){return directionVector(this.held.values());}
 press(id,key=id){
  if(!jogKeys[key]||this.held.has(id)||!this.allowed()||!['idle','starting','active'].includes(this.phase))return;
  this.held.set(id,key);
  if(this.phase==='idle')this.begin();else this.changed();
 }
 async begin(){
  const epoch=++this.epoch;this.phase='starting';this.pending=true;this.reason='';this.changed();
  try{
   const lease=await this.startRequest();this.lease=lease;this.seq=0;
   if(epoch!==this.epoch||!this.held.size||!this.allowed()){
    this.phase='stopping';this.publish([0,0,0]);this.requestStop();
   }else{this.phase='active';this.publish(this.vector());}
  }catch(error){
   this.held.clear();this.reason=error.message;
   // A timeout is an unknown result. A definitive backend refusal carries rejected=true.
   this.phase=error.rejected?'idle':'unknown';
   if(!error.rejected)this.requestStop();
  }finally{this.pending=false;this.changed();}
 }
 publish(linear){if(this.lease)this.send({...this.lease,seq:++this.seq,linear,speed:this.speed});}
 release(id){
  if(!this.held.delete(id))return;
  if(!this.held.size||!this.vector().some(Boolean))this.stop('按键已释放');else this.changed();
 }
 requestStop(){try{Promise.resolve(this.stopRequest()).catch(()=>{});}catch{}}
 stop(reason='已请求停止'){
  if(this.phase==='idle')return;
  ++this.epoch;this.held.clear();this.reason=reason;
  if(this.phase!=='unknown')this.phase='stopping';
  try{this.publish([0,0,0]);}catch{}
  this.requestStop();this.changed();
 }
 tick(){
  if(this.phase!=='active')return;
  if(!this.allowed())return this.stop('控制状态或反馈失效');
  try{this.publish(this.vector());}catch{this.stop('连接已断开');}
 }
 server(status,fresh,authority={}){
  if(!this.locked)return;
  if(!fresh){if(this.phase==='active'||this.phase==='starting')this.stop('状态过期，等待核实停止');return;}
  if(this.pending)return;
  if(status?.token!==this.lease?.token){
   // A lost start response leaves the browser without a usable lease.
   // Recover only from a fresh, authoritative idle coordinator state;
   // an active session from another page must remain locked.
   if(this.phase==='unknown'&&authority.idle&&status?.phase==='stopped'){
    this.held.clear();this.lease=null;this.phase='idle';this.reason='已从 ROS 空闲状态恢复';this.changed();this.finished();
   }
   return;
  }
  if(status.phase==='fault'){this.held.clear();this.phase='unknown';this.reason=status.reason;this.changed();}
  else if(status.phase==='stopping'&&this.phase==='active')this.stop(status.reason||'ROS 正在停止');
  else if(status.phase==='stopped'){
   this.held.clear();this.phase='idle';this.reason=status.reason||'已确认静止';this.lease=null;this.changed();this.finished();
  }
 }
}
