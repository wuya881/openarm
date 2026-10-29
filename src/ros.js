export class RosConnection {
 constructor(onStatus,onMessage){this.onStatus=onStatus;this.onMessage=onMessage;this.pending=new Map();this.sequence=0;this.socket=null;}
 connect(url){this.close();const socket=new WebSocket(url);this.socket=socket;socket.onopen=()=>{if(this.socket===socket)this.onStatus("connected")};socket.onmessage=e=>{if(this.socket!==socket)return;let d;try{d=JSON.parse(e.data)}catch{return}if(d.op==="service_response"&&this.pending.has(d.id)){const p=this.pending.get(d.id);clearTimeout(p.timer);this.pending.delete(d.id);d.result?p.resolve(d.values):p.reject(Error(typeof d.values==="string"?d.values:JSON.stringify(d.values)));}else this.onMessage(d);};socket.onerror=()=>{if(this.socket===socket)this.onStatus("error")};socket.onclose=()=>{if(this.socket===socket){this.socket=null;this.rejectPending();this.onStatus("closed")}};}
 rejectPending(){for(const p of this.pending.values()){clearTimeout(p.timer);p.reject(Error("ROS 连接已断开"))}this.pending.clear();}
 close(){if(this.socket){const s=this.socket;this.socket=null;s.close();}this.rejectPending();}
 get connected(){return this.socket?.readyState===WebSocket.OPEN}
 send(data){if(!this.connected)throw Error("请先连接 ROS");this.socket.send(JSON.stringify(data));}
 subscribe(topic,type,throttle=200){this.send({op:"subscribe",topic,type,throttle_rate:throttle});}
 call(service,args={},timeout=12000){return new Promise((resolve,reject)=>{const id="web-"+(++this.sequence);const timer=setTimeout(()=>{this.pending.delete(id);reject(Error("服务响应超时："+service))},timeout);this.pending.set(id,{resolve,reject,timer});try{this.send({op:"call_service",id,service,args})}catch(e){clearTimeout(timer);this.pending.delete(id);reject(e)}});}
}
