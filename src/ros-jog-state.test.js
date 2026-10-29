import {test} from 'node:test';
import assert from 'node:assert/strict';
import {JogSession,directionVector} from './ros-jog-state.js';
const lease={token:'t',arm:'left',session:'s',generation:2};
const flush=()=>new Promise(resolve=>setTimeout(resolve,0));

test('启动回滚未知保持锁，丢失应答后仅允许权威空闲状态解除锁',async()=>{
 const jog=new JogSession({start:async()=>{throw Error('timeout')},send:()=>{},stop:async()=>{},allowed:()=>true});
 jog.press('ArrowRight');await flush();assert.equal(jog.phase,'unknown');
 jog.server({phase:'stopped',token:'lost-token'},true);assert.equal(jog.phase,'unknown');
 jog.server({phase:'active',token:'other-tab'},true,{idle:false});assert.equal(jog.phase,'unknown');
 jog.server({phase:'stopped',token:'lost-token'},true,{idle:true});assert.equal(jog.phase,'idle');
 assert.equal(jog.held.size,0);
});

test('方向和组合键按 world 映射且矢量不超过单位长度',()=>{
 const v=directionVector(['ArrowLeft','PageUp']);assert.ok(Math.abs(v[0]+Math.SQRT1_2)<1e-12);assert.equal(v[1],0);assert.ok(Math.abs(v[2]-Math.SQRT1_2)<1e-12);
 assert.deepEqual(directionVector(['ArrowUp','ArrowDown']),[0,0,0]);
});
test('按住持续发指令，松开后停止且不再发非零指令',async()=>{
 const sent=[];let stops=0;
 const jog=new JogSession({start:async()=>lease,send:d=>sent.push(d),stop:async()=>stops++,allowed:()=>true});
 jog.press('ArrowRight');await flush();jog.tick();
 assert.equal(sent.at(-1).linear[0],1);assert.equal(sent.at(-1).speed,0.005);
 jog.release('ArrowRight');jog.tick();
 assert.equal(stops,1);assert.deepEqual(sent.at(-1).linear,[0,0,0]);assert.equal(jog.phase,'stopping');
 jog.server({phase:'stopped',token:'t'},true);assert.equal(jog.phase,'idle');
});
test('启动应答迟于释放不能恢复运动',async()=>{
 let resolve;const sent=[];let stops=0;
 const jog=new JogSession({start:()=>new Promise(r=>resolve=r),send:d=>sent.push(d),stop:async()=>stops++,allowed:()=>true});
 jog.press('ArrowUp');jog.release('ArrowUp');resolve(lease);await flush();jog.tick();
 assert.ok(stops>=1);assert.equal(sent.some(d=>d.linear.some(Boolean)),false);assert.notEqual(jog.phase,'active');
});
test('断线、状态过期或服务故障清空按键，恢复不会自动续动',async()=>{
 let allowed=true;const sent=[];
 const jog=new JogSession({start:async()=>lease,send:d=>sent.push(d),stop:async()=>{},allowed:()=>allowed});
 jog.press('PageDown');await flush();allowed=false;jog.tick();
 assert.equal(jog.phase,'stopping');assert.equal(jog.held.size,0);
 jog.server({phase:'stopped',token:'t'},true);allowed=true;jog.tick();
 assert.equal(jog.phase,'idle');assert.equal(sent.filter(d=>d.linear.some(Boolean)).length,1);
});
test('停止未确认不可换速度后继续、不可启动其他会话',async()=>{
 let starts=0;const jog=new JogSession({start:async()=>{starts++;return lease},send:()=>{},stop:async()=>{},allowed:()=>true});
 jog.press('ArrowLeft');await flush();jog.stop('切臂');jog.press('ArrowRight');
 assert.equal(starts,1);assert.equal(jog.held.size,0);
 jog.server({phase:'fault',token:'t',reason:'timeout'},true);assert.equal(jog.phase,'unknown');
});
