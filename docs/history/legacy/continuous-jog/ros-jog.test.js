import {test} from 'node:test';
import assert from 'node:assert/strict';
import {RosJogPanel} from './ros-jog.js';
import {JogSession} from '../../../../src/ros-jog-state.js';

const lease={token:'new-token',arm:'left',session:'coordinator-session',generation:4};
const flush=()=>new Promise(resolve=>setTimeout(resolve,0));

function fixture(){
 const state={ready:true,session:lease.session,generation:lease.generation,busy:false,owner:null,arms:{left:{state:'on'}},jog:{phase:'stopped',token:'previous-token',starting:false,available:{left:true}}};
 const panel={freshStatus:()=>true,isVerified:()=>true,getFresh:()=>true,isBusy:()=>false,getSide:()=>'left',getPower:()=>({state,pending:false,ready:true})};
 const sent=[];
 panel.session=new JogSession({
  start:async()=>{
   state.busy=true;state.owner='motion';state.jog.starting=true;
   return lease;
  },
  send:command=>sent.push(command),stop:async()=>{},allowed:()=>RosJogPanel.prototype.allowed.call(panel)
 });
 return {state,panel,sent};
}

test('启动应答先于新会话状态时，旧 starting 状态不会误停已授权的点动',async()=>{
 const {state,panel,sent}=fixture();
 panel.session.press('ArrowUp');await flush();
 assert.equal(panel.session.phase,'active');
 assert.deepEqual(sent[0].linear,[0,1,0]);
 panel.session.tick();assert.equal(panel.session.phase,'active');
 state.jog={...state.jog,starting:false,phase:'active',token:lease.token};
 panel.session.tick();assert.equal(panel.session.phase,'active');
 panel.session.release('ArrowUp');
 assert.equal(panel.session.phase,'stopping');assert.deepEqual(sent.at(-1).linear,[0,0,0]);
});

test('启动过渡不能绕过会话、代数、停止状态或其他页面持有的点动',async()=>{
 for(const update of [
  state=>{state.session='other-session';},
  state=>{state.generation++;},
  state=>{state.jog.starting=false;},
  state=>{state.latched_error='fault';},
  state=>{state.arms.left.state='off';}
 ]){
  const {state,panel}=fixture();panel.session.lease=lease;panel.session.phase='active';
  state.busy=true;state.owner='motion';state.jog.starting=true;update(state);
  assert.equal(RosJogPanel.prototype.allowed.call(panel),false);
 }
});

test('reconnecting to an older coordinator cannot send an unsupported retained speed',async()=>{
 const {state,panel,sent}=fixture();
 state.jog.max_speed=.02;panel.session.speed=.05;
 panel.session.press('ArrowUp');await flush();
 assert.equal(sent.length,0);
 assert.equal(RosJogPanel.prototype.allowed.call(panel),false);
 panel.session.speed=.02;
 assert.equal(RosJogPanel.prototype.allowed.call(panel),true);
 panel.session.press('ArrowUp');await flush();
 assert.equal(sent[0].speed,.02);
});

test('an idle coordinator capability downgrade resets the selected rate without starting motion',async()=>{
 const {state,panel,sent}=fixture();
 panel.session.speed=.05;panel.stop=reason=>panel.session.stop(reason);panel.render=()=>{};
 panel.authorityStatus=()=>({idle:true});
 RosJogPanel.prototype.handle.call(panel,{op:'publish',topic:'/openarm_web/status',msg:{data:JSON.stringify(state)}});
 assert.equal(panel.session.speed,.005);
 assert.equal(panel.session.phase,'idle');
 assert.equal(sent.length,0);
});

test('an active capability downgrade clears held input, stops, and cannot resume automatically',async()=>{
 const {state,panel,sent}=fixture();
 state.jog.max_speed=.05;panel.session.speed=.05;
 panel.session.press('ArrowUp');await flush();
 assert.equal(panel.session.phase,'active');
 panel.stop=reason=>panel.session.stop(reason);panel.render=()=>{};
 panel.authorityStatus=()=>({idle:false});
 RosJogPanel.prototype.handle.call(panel,{op:'publish',topic:'/openarm_web/status',msg:{data:JSON.stringify({...state,jog:{...state.jog,max_speed:.02}})}});
 assert.equal(panel.session.phase,'stopping');
 assert.equal(panel.session.held.size,0);
 assert.deepEqual(sent.at(-1).linear,[0,0,0]);
 const count=sent.length;panel.session.tick();
 assert.equal(sent.length,count);
});
