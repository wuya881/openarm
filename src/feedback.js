import {validatePositions} from "./motion.js";

// Display only: tolerate bounded position noise over one second. Power-off
// stillness checks remain in the ROS coordinator and do not use this lamp.
const motionWindow=1000,motionFreshness=500,motionPositionRange=0.003;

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
   let samples=this.motionSamples[name];
   if(!samples||now-this.received[name]>=motionFreshness||now<this.received[name])samples=[];
   if(samples.at(-1)?.at===now)samples.pop();
   samples.push({at:now,value});
   // Keep the sample just before the window boundary so a complete window
   // remains available even when ROS delivery is not exactly periodic.
   while(samples.length>1&&samples[1].at<=now-motionWindow)samples.shift();
   this.motionSamples[name]=samples;
   this.positions[name]=value;this.received[name]=now;
  }
  return {...this.positions};
 }
 fresh(arm,now=Date.now()){
  return Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`).every(name=>Number.isFinite(this.positions[name])&&this.received[name]!==undefined&&now-this.received[name]<2500);
 }
 motion(arm,now=Date.now()){
  const names=Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`);
  if(!this.fresh(arm,now)||names.some(n=>now-this.received[n]>=motionFreshness))return "unknown";
  const windows=names.map(n=>this.motionSamples[n]);
  if(windows.some(samples=>samples.length<2))return "unknown";
  if(windows.some(samples=>{
   let min=Infinity,max=-Infinity;
   for(const sample of samples){min=Math.min(min,sample.value);max=Math.max(max,sample.value);}
   return max-min>motionPositionRange;
  }))return "moving";
  return windows.every(samples=>samples.at(-1).at-samples[0].at>=motionWindow)?"stopped":"unknown";
 }
 measurement(name,field,now=Date.now()){
  if(this.received[name]===undefined)return {state:'waiting',value:null};
  if(now-this.received[name]>=2500)return {state:'stale',value:null};
  const value=(field==='position'?this.positions:this[field])?.[name];
  return Number.isFinite(value)?{state:'live',value}:{state:'missing',value:null};
 }
 clear(){this.positions={};this.velocity={};this.effort={};this.received={};this.motionSamples={};}
}

export function planPowerValid(generation,state){
 return Number.isInteger(generation)&&state?.generation===generation&&state.ready&&!state.busy&&!state.latched_error;
}
