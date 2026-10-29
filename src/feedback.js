import {validatePositions} from "./motion.js";

export class JointFeedback {
 constructor(){this.clear();}
 update(names,positions,now=Date.now(),message={}){
  const values=validatePositions(names,positions);
  for(const field of ['velocity','effort']){
   const data=message[field];
   names.forEach((name,i)=>{
    if(Array.isArray(data)&&data.length===names.length&&Number.isFinite(data[i]))this[field][name]=data[i];
    else delete this[field][name];
   });
  }
  for(const [name,value] of Object.entries(values)){
   if(Number.isFinite(this.positions[name])&&now-this.received[name]<2500){
    this.compared[name]=now;
    if(Math.abs(value-this.positions[name])>0.0001)this.moved[name]=now;
   }else{delete this.compared[name];delete this.moved[name];}
   this.positions[name]=value;this.received[name]=now;
  }
  return {...this.positions};
 }
 fresh(arm,now=Date.now()){
  return Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`).every(name=>Number.isFinite(this.positions[name])&&this.received[name]!==undefined&&now-this.received[name]<2500);
 }
 motion(arm,now=Date.now()){
  const names=Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`);
  if(!this.fresh(arm,now)||names.some(n=>this.compared[n]===undefined||now-this.compared[n]>=2500))return "unknown";
  return names.some(n=>this.moved[n]!==undefined&&now-this.moved[n]<400)?"moving":"stopped";
 }
 measurement(name,field,now=Date.now()){
  if(this.received[name]===undefined)return {state:'waiting',value:null};
  if(now-this.received[name]>=2500)return {state:'stale',value:null};
  const value=(field==='position'?this.positions:this[field])?.[name];
  return Number.isFinite(value)?{state:'live',value}:{state:'missing',value:null};
 }
 clear(){this.positions={};this.velocity={};this.effort={};this.received={};this.compared={};this.moved={};}
}

export function planPowerValid(generation,state){
 return Number.isInteger(generation)&&state?.generation===generation&&state.ready&&!state.busy&&!state.latched_error;
}
