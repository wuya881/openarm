import {test} from "node:test";
import assert from "node:assert/strict";
import * as power from "./power.js";
test("失能、过期和故障协调状态拒绝执行",()=>{
 const state={ready:true,mode:"mock",busy:false,arms:{left:{state:"off"},right:{state:"on"}}};
 assert.equal(power.canMove(state,"left",0),false);
 assert.equal(power.canMove(state,"right",0),true);
 assert.equal(power.canMove(state,"right",3000),false);
 assert.equal(power.canMove({...state,latched_error:"failed"},"right",0),false);
 assert.equal(power.canMove({...state,mode:"real"},"right",0),false);
 assert.equal(power.canMove({...state,busy:true},"right",0),false);
});
test("运行中的状态不能当成上下电完成",()=>{
 assert.equal(power.stateLabel("on"),"模拟已上电");
 assert.equal(power.stateLabel("off"),"模拟已下电");
 assert.equal(power.stateLabel("fault"),"状态异常");
 assert.equal(power.stateLabel(undefined),"状态未知");
});
test('实机必须有明确轨迹能力，且不允许模拟上下电',()=>{
 const state={ready:true,mode:'real',busy:false,arms:{left:{state:'on'},right:{state:'on'}},features:{trajectory:{left:true,right:false}}};
 assert.equal(power.canMove(state,'left',0),true);
 assert.equal(power.canMove(state,'right',0),false);
 assert.equal(power.canMove({...state,features:{}},'left',0),false);
 assert.equal(power.canMove(state,'left',3000),false);
 assert.equal(power.canPower(state,'left',false,0),false);
 assert.equal(power.canPower(state,'left',true,0),false);
 assert.equal(power.stateLabel('on','real'),'ROS 控制器已激活');
});
test("运动中可以请求下电，切换中和故障时拒绝",()=>{
 const state={ready:true,mode:"mock",busy:true,owner:"motion",arms:{left:{state:"on"}}};
 assert.equal(power.canPower(state,"left",false,0),true);
 assert.equal(power.canPower({...state,owner:"power-id"},"left",false,0),false);
 assert.equal(power.canPower({...state,latched_error:"fault"},"left",false,0),false);
 assert.equal(power.canPower(state,"left",false,3000),false);
 assert.equal(power.canPower(state,"left",true,0),false);
});
test("实机开启上下电能力后才允许操作，且仍受故障与新鲜度约束",()=>{
 const state={ready:true,mode:"real",busy:false,arms:{left:{state:"off"},right:{state:"on"}},features:{power:true,trajectory:{left:true,right:true}}};
 assert.equal(power.canPower(state,"left",true,0),true);
 assert.equal(power.canPower(state,"left",false,0),false);
 assert.equal(power.canPower({...state,features:{power:false,trajectory:{left:true,right:true}}},"left",true,0),false);
 assert.equal(power.canPower({...state,latched_error:"failed"},"left",true,0),false);
 assert.equal(power.canPower(state,"left",true,3000),false);
 assert.equal(power.canPower(state,"right",true,0),false);
});
test("实机文案必须说明通电会回零、断电会先归零，且下电要先托住该臂",()=>{
 const state={ready:true,mode:"real",busy:false,arms:{left:{state:"off"}},features:{power:true}};
 const on=power.powerCopy(state,"left",true);
 assert.match(on.body,/回零/);
 assert.equal(on.okLabel,"确认上电并回零");
 const off=power.powerCopy(state,"left",false);
 assert.match(off.body,/零位/);
 // D8 的意图现在只能靠文案承担（勾选框随 Task 8 取消）：必须说清断电会失去力矩、会掉落、先托住
 assert.match(off.body,/失去保持力矩/);
 assert.match(off.body,/托住/);
 assert.equal(off.okLabel,"确认归零后失能");
 // mock 分支返回今天那句模拟下电文案（它现在活在构造函数里），不要求支撑提醒
 const mock=power.powerCopy({...state,mode:"mock"},"left",false);
 assert.equal(typeof mock.body,"string");
 assert.match(mock.body,/虚拟硬件/);
 // D17：上一次已知姿态不在零位（或读不出来）时，上电文案必须换成警告
 const odd={...state,arms:{left:{state:"off",at_zero:false}}};
 assert.match(power.powerCopy(odd,"left",true).body,/不在零位/);
 assert.match(power.powerCopy(odd,"left",true).body,/手动/);
 assert.match(power.powerCopy({...state,arms:{left:{state:"off"}}},"left",true).body,/不在零位/);
 assert.doesNotMatch(power.powerCopy({...state,arms:{left:{state:"off",at_zero:true}}},"left",true).body,/不在零位/);
});
test("实机阶段文案",()=>{
 assert.equal(power.stageLabel("real","homing"),"规划受控回到零位");
 assert.equal(power.stageLabel("real","recording"),"记录当前位置");
 assert.equal(power.stageLabel("mock","homing"),"homing");   // mock 未收录的阶段仍回落到原 stage 名
 assert.equal(power.stageLabel("mock","no_such_stage"),"no_such_stage");   // 保留 `?? stage` 兜底，别只写成 stages[stage]
 assert.equal(power.stageLabel("real","no_such_stage"),"no_such_stage");   // real 分支同样要有兜底
});

// pass 19 / fix round 1（I1）：下面六条是 stub-DOM 用例。mock 下永不弹「上电确认」框，四个 mock 哨兵的确认路径也全走
// #power-off ⇒ 「实机 + 上电确认」这一支在 npm test 与哨兵两层都进不去；这六条用假 document 构造真实 PowerPanel 把它钉住。
function domStub(){
 const nodes=new Map();
 globalThis.document={getElementById(id){
  if(!nodes.has(id))nodes.set(id,{hidden:true,disabled:false,textContent:"",dataset:{},onclick:null,querySelector:()=>({textContent:""})});
  return nodes.get(id);
 }};
 return nodes;
}
function realState(over={}){
 return {mode:"real",ready:true,error:"",generation:7,busy:false,latched_error:null,
  features:{trajectory:{left:true,right:true},power:true,home:true},
  arms:{left:{state:"off",at_zero:false},right:{state:"on",at_zero:true}},...over};
}
function panelFor(state,sideRef,calls,logs){
 const ros={connected:true,call:async(service)=>{calls.push(service);return {success:true,message:JSON.stringify(state)};}};
 return new power.PowerPanel(ros,()=>sideRef.side,()=>{},m=>logs.push(m),()=>"stopped");
}
const tick=()=>new Promise(r=>setTimeout(r,0));

test('协调状态可独立显示，但运动核验通过前不能发送上下电请求',async()=>{
 const nodes=domStub(),calls=[];let verified=false;
 const state=realState();
 const ros={connected:true,call:async service=>{calls.push(service);return {success:true,message:JSON.stringify(state)};}};
 const panel=new power.PowerPanel(ros,()=> 'left',()=>{},()=>{},()=> 'stopped',()=>verified);
 panel.update(state);
 assert.equal(nodes.get('power-state-right').textContent,'ROS 控制器已激活');
 assert.equal(panel.canMove('right'),false);
 assert.equal(nodes.get('power-on').disabled,true);
 assert.match(nodes.get('power-availability').textContent,/核验/);
 await panel.request(true,'left');
 assert.deepEqual(calls,[]);
 verified=true;panel.render();
 assert.equal(panel.canMove('right'),true);
 assert.equal(nodes.get('power-on').disabled,false);
});
test("实机上电文案不再承诺回位（旧后端的阶段名只兜底显示）",()=>{
 const state=realState();
 const away={...state,arms:{...state.arms,left:{state:"off",at_zero:false}}};
 const near={...state,arms:{...state.arms,left:{state:"off",at_zero:true}}};
 for(const [name,s] of [["不在零位",away],["已在零位",near]]){
  const body=power.powerCopy(s,"left",true).body;
  assert.doesNotMatch(body,/回位/,name+body);          // 「回位」这个词只许出现在禁止名单里
  assert.match(body,/不再自动回到下电前/,name+body);    // 文案必须明确说出「不再自动回去」
  assert.match(body,/停在零位/,name+body);
 }
 assert.match(power.powerCopy(away,"left",true).body,/不在零位/);
 assert.match(power.powerCopy(away,"left",true).body,/手动/);
 assert.match(power.powerCopy(near,"left",true).body,/回零/);
 // 旧 ZIP（仍带回位）配新网页：原始阶段名兜底，不许编中文，更不许假装回位发生过
 assert.equal(power.stageLabel("real","restoring"),"restoring");
 assert.equal(power.stageLabel("real","verifying_restore"),"verifying_restore");
 assert.equal(power.stageLabel("real","restore_incomplete"),"restore_incomplete");
});

test('fresh observed ROS states remain visible during a latched power fault without permitting commands',()=>{
 const nodes=domStub();const side={side:'right'},calls=[];
 const panel=panelFor(realState(),side,calls,[]);
 panel.update(realState({ready:false,state_fresh:true,busy:true,owner:'failed-power',
  latched_error:'右臂零位等待超时',operation:{id:'failed-power',arm:'right',target:'on',stage:'fault'},
  arms:{left:{state:'off'},right:{state:'on'}}}));
 assert.equal(nodes.get('power-state-left').textContent,'ROS 控制器未激活');
 assert.equal(nodes.get('power-state-right').textContent,'ROS 控制器已激活');
 assert.equal(nodes.get('power-servo').dataset.state,'on');
 assert.match(nodes.get('power-phase').textContent,/右臂零位等待超时/);
 assert.equal(panel.canMove('right'),false);
 for(const id of ['power-on','power-off','power-confirm-ok'])assert.equal(nodes.get(id).disabled,true);
 assert.deepEqual(calls,[]);
 panel.received-=3000;panel.render();
 assert.equal(nodes.get('power-servo').dataset.state,'unknown');
 panel.update({...panel.state,state_fresh:false});
 assert.equal(nodes.get('power-state-right').textContent,'状态未知');
});

test('late status response cannot overwrite a newer per-arm publication',async()=>{
 domStub();const panel=panelFor(realState(),{side:'left'},[],[]);
 let reply;panel.ros.call=()=>new Promise(resolve=>reply=resolve);
 const refresh=panel.refresh();
 const live=realState({generation:8,arms:{left:{state:'off'},right:{state:'on'}}});
 panel.update(live);
 reply({success:true,message:JSON.stringify(realState({generation:7}))});await refresh;
 assert.equal(panel.state.generation,8);
 assert.equal(panel.canMove('right'),true);assert.equal(panel.canMove('left'),false);
});

test('disconnect discards an in-flight status response without resurrecting state',async()=>{
 domStub();const panel=panelFor(realState(),{side:'left'},[],[]);
 let reply;panel.ros.call=()=>new Promise(resolve=>reply=resolve);
 const refresh=panel.refresh();panel.disconnect();
 reply({success:true,message:JSON.stringify(realState())});await refresh;
 assert.equal(panel.state,null);assert.equal(panel.ready,false);
});

test('late failed refresh cannot erase a new connected state',async()=>{
 domStub();const panel=panelFor(realState(),{side:'left'},[],[]);
 let fail;panel.ros.call=()=>new Promise((_,reject)=>fail=reject);
 const old=panel.refresh();panel.disconnect();panel.update(realState({generation:9}));
 fail(Error('old socket closed'));await old;
 assert.equal(panel.state.generation,9);assert.equal(panel.canMove('right'),true);
});

test('real power status shows the selected arm off and retains transition progress',()=>{
 const nodes=domStub();const side={side:'left'},calls=[];
 const panel=panelFor(realState(),side,calls,[]);panel.update(realState());
 assert.match(nodes.get('power-current').textContent,/未激活|OFF/);
 assert.match(nodes.get('power-servo').dataset.state,/off/);
 side.side='right';panel.render();assert.equal(panel.canMove('right'),true);
 assert.match(nodes.get('power-current').textContent,/右臂/);assert.deepEqual(calls,[]);
 panel.update(realState({busy:true,operation:{id:'power',arm:'left',stage:'verifying_home'}}));
 assert.match(nodes.get('power-phase').textContent,/左臂.*零位/);
});

test("DOM1 实机上电必须先弹确认框，确认后发的是 enable",async()=>{
 const nodes=domStub();const calls=[],logs=[];const side={side:"left"};
 const state=realState();const panel=panelFor(state,side,calls,logs);
 panel.update(state);
 panel.$("power-on").onclick();
 assert.equal(nodes.get("power-confirm").hidden,false);
 assert.equal(nodes.get("power-confirm-ok").textContent,"确认上电并回零");
 assert.deepEqual(calls,[],"点『上电』本身不该发请求");
 await panel.$("power-confirm-ok").onclick();
 await tick();
 assert.ok(calls.includes("/openarm_web/left_enable"),JSON.stringify(calls));
 assert.ok(!calls.includes("/openarm_web/left_disable"),JSON.stringify(calls));
});

test("DOM2 确认按钮的禁用判据跟着 confirmOn 与当前状态走",async()=>{
 const nodes=domStub();const calls=[],logs=[];const side={side:"left"};
 const state=realState();const panel=panelFor(state,side,calls,logs);
 panel.update(state);panel.openConfirm(true);
 assert.equal(nodes.get("power-confirm-ok").disabled,false);
 panel.update(realState({arms:{left:{state:"on",at_zero:true},right:{state:"on",at_zero:true}}}));
 assert.equal(nodes.get("power-confirm-ok").disabled,true,"臂已经通电时『确认上电』必须变灰");
 assert.equal(nodes.get("power-on").disabled,true);
 await tick();
});

test("DOM3 实机阶段名必须走中文表（阶段只出现在日志里）",async()=>{
 const nodes=domStub();const calls=[],logs=[];const side={side:"left"};
 const state=realState({operation:{id:"op-1",arm:"left",stage:"homing"}});
 const panel=panelFor(state,side,calls,logs);
 panel.update(state);
 const all=logs.join(" | ");
 assert.ok(!all.includes("restoring"),all);
 assert.ok(all.includes("左臂"),all);
 assert.ok(all.includes("规划受控回到零位"),all);
 await tick();
});

test("DOM4 实机能力位两种文案都要能到",async()=>{
 const nodes=domStub();
 const a=panelFor(realState(),{side:"left"},[],[]);a.update(realState());
 assert.equal(nodes.get("power-phase").textContent,"官方实机控制器 · 上下电可用");
 assert.match(a.$('power-availability').textContent,/可上电/);
 assert.match(a.$('power-on-title').textContent,/上电.*回零/);
 assert.match(a.$('power-off-title').textContent,/归零.*失能/);
 const off=realState({features:{power:false,trajectory:{left:true,right:true}}});
 const b=panelFor(off,{side:"left"},[],[]);b.update(off);
 assert.equal(nodes.get("power-phase").textContent,"官方实机控制器 · 网页上下电未开放");
 assert.match(b.$('power-availability').textContent,/未开放/);
 b.received=Date.now()-3000;b.render();
 assert.match(b.$('power-availability').textContent,/过期/);
 await tick();
});

test("DOM5 mock 上电仍然直连、不弹框",async()=>{
 const nodes=domStub();const calls=[],logs=[];const side={side:"left"};
 const state={mode:"mock",ready:true,busy:false,generation:1,arms:{left:{state:"off"},right:{state:"on"}}};
 const panel=panelFor(state,side,calls,logs);
 panel.update(state);
 panel.$("power-on").onclick();
 assert.ok(calls.includes("/openarm_web/left_enable"),JSON.stringify(calls));
 assert.equal(panel.$("power-confirm").hidden,true);
 await tick();
});

test("DOM6 确认按钮必须用开框时捕获的臂",async()=>{
 const nodes=domStub();const calls=[],logs=[];const side={side:"left"};
 const state=realState();const panel=panelFor(state,side,calls,logs);
 panel.update(state);
 panel.openConfirm(true);
 side.side="right";
 await panel.$("power-confirm-ok").onclick();
 await tick();
 assert.ok(calls.includes("/openarm_web/left_enable"),JSON.stringify(calls));
 assert.ok(!calls.includes("/openarm_web/right_enable"),JSON.stringify(calls));
});

test("DOM7 下电也要弹确认框，确认后发的是 disable 而不是 enable",async()=>{
 const nodes=domStub();const calls=[],logs=[];const side={side:"left"};
 const state=realState({arms:{left:{state:"on",at_zero:true},right:{state:"on",at_zero:true}}});
 const panel=panelFor(state,side,calls,logs);
 panel.update(state);
 panel.$("power-off").onclick();
 assert.equal(nodes.get("power-confirm").hidden,false);
 assert.equal(nodes.get("power-confirm-ok").textContent,"确认归零后失能");
 assert.deepEqual(calls,[],"点『下电』本身不该发请求");
 await panel.$("power-confirm-ok").onclick();
 await tick();
 assert.ok(calls.includes("/openarm_web/left_disable"),JSON.stringify(calls));
 assert.ok(!calls.includes("/openarm_web/left_enable"),JSON.stringify(calls));
});

// pass 23 / D13 + D25：联锁从「任一臂断电两臂都禁止运动」改为按臂放行。另一臂不是 'on' 时，
// 碰撞检查看到的断电臂姿态是假的（反馈冻结在最后一个值、臂还可能被推动）⇒ 确认框文案必须警示；
// 两臂都通电、或状态载荷根本没带 arms 时都不许乱报。
const interlockState=over=>Object.assign({ready:true,mode:"real",busy:false,latched_error:null,
 features:{power:true,trajectory:{left:true,right:true}},arms:{left:{state:"off",at_zero:true},right:{state:"off",at_zero:true}}},over);

test("按臂放行：另一臂断电时，实机上下电文案末尾都要警示姿态不可信",()=>{
 const state=interlockState();
 const on=power.powerCopy(state,"left",true);
 const off=power.powerCopy(state,"left",false);
 assert.match(on.body,/另一臂处于断电状态，姿态不可信，本次运动的碰撞检查不可靠。/,on.body);
 assert.match(off.body,/另一臂处于断电状态，姿态不可信，本次运动的碰撞检查不可靠。/,off.body);
 assert.ok(on.body.endsWith("本次运动的碰撞检查不可靠。"),"警示要追加在末尾："+on.body);
 assert.ok(off.body.endsWith("本次运动的碰撞检查不可靠。"),"警示要追加在末尾："+off.body);
 assert.equal(on.okLabel,"确认上电并回零");
 assert.equal(off.okLabel,"确认归零后失能");
 // 方向对称：左臂断电、右臂通电 ⇒ 问右臂要警示，问左臂不要
 const mixed=interlockState({arms:{left:{state:"off",at_zero:true},right:{state:"on",at_zero:true}}});
 assert.match(power.powerCopy(mixed,"right",true).body,/姿态不可信/,power.powerCopy(mixed,"right",true).body);
 assert.doesNotMatch(power.powerCopy(mixed,"left",true).body,/姿态不可信/,power.powerCopy(mixed,"left",true).body);
});

test("按臂放行：两臂都通电时不出现姿态不可信的警示",()=>{
 const state=interlockState({arms:{left:{state:"on",at_zero:true},right:{state:"on",at_zero:true}}});
 for(const arm of ["left","right"])for(const on of [true,false])
  assert.doesNotMatch(power.powerCopy(state,arm,on).body,/姿态不可信/,arm+" "+(on?"上电":"下电"));
});

test("按臂放行：状态载荷缺 arms 时不追加警示",()=>{
 const bare={ready:true,mode:"real",busy:false,latched_error:null,features:{power:true,trajectory:{left:true,right:true}}};
 assert.doesNotMatch(power.powerCopy(bare,"left",true).body,/姿态不可信/,power.powerCopy(bare,"left",true).body);
 assert.doesNotMatch(power.powerCopy(bare,"left",false).body,/姿态不可信/,power.powerCopy(bare,"left",false).body);
});

// pass 23 / D25 ③：警示的第二处是状态行 #power-description（基础文案由 src/main.js:105 在连接时写入一次，
// render() 每 0.2 秒跑）⇒ 面板把首次渲染时的文本缓存成基础文案，之后只追加/移除警示句，绝不改写基础文案本身。
test("DOM8 实机另一臂断电时状态行出现警示",async()=>{
 const nodes=domStub();const calls=[],logs=[];const side={side:"left"};
 const panel=panelFor(realState(),side,calls,logs);
 panel.$("power-description").textContent="实机基础文案。";
 panel.update(realState({arms:{left:{state:"off",at_zero:false},right:{state:"off",at_zero:false}}}));
 const text=nodes.get("power-description").textContent;
 assert.ok(text.startsWith("实机基础文案。"),text);
 assert.ok(text.includes("另一臂处于断电状态，姿态不可信，本次运动的碰撞检查不可靠。"),text);
 assert.ok(text.endsWith("本次运动的碰撞检查不可靠。"),text);
 await tick();
});

test("DOM9 两臂都在时状态行不加警示，随后断电才加",async()=>{
 const nodes=domStub();const calls=[],logs=[];const side={side:"left"};
 const panel=panelFor(realState(),side,calls,logs);
 panel.$("power-description").textContent="实机基础文案。";
 panel.update(realState({arms:{left:{state:"off",at_zero:false},right:{state:"on",at_zero:true}}}));
 assert.equal(nodes.get("power-description").textContent,"实机基础文案。","另一臂通电时状态行必须逐字不变");
 panel.update(realState({arms:{left:{state:"off",at_zero:false},right:{state:"off",at_zero:false}}}));
 assert.ok(nodes.get("power-description").textContent.endsWith("本次运动的碰撞检查不可靠。"),nodes.get("power-description").textContent);
 await tick();
});

// 自审时 D3 变异（把这一行的 mode==="real" 门槛删掉）在 85 条用例下全绿 ⇒ 补下面这条守住 D25 ③ 的第三句要求
// 「虚拟模式完全不动」：mock 状态里另一臂也不是 'on'，如果面板在 mock 下也去写状态行，就会把实机警示贴到虚拟界面上。
test("DOM10 虚拟模式下状态行完全不动",async()=>{
 const nodes=domStub();const calls=[],logs=[];const side={side:"left"};
 const panel=panelFor(realState(),side,calls,logs);
 panel.$("power-description").textContent="虚拟基础文案。";
 panel.update({mode:"mock",ready:true,busy:false,generation:1,arms:{left:{state:"off"},right:{state:"off"}}});
 assert.equal(nodes.get("power-description").textContent,"虚拟基础文案。","虚拟模式不许改写状态行");
 await tick();
});

// pass 24 Minor：去重键原本是 `${op.id}:${op.stage}`。同一个操作的同一个 stage 被写两次（第一次不带 error、
// 第二次带提示）时，第二次会被静默丢掉 —— 那时只靠后端「每 stage 只写一次」的纪律成立，前端没兜住。
// 下面这条把「同 id + 同 stage + 不同 error ⇒ 必须再记一条」和「完全相同的载荷不刷屏」一起钉住。
test("DOM11 同一阶段第二次带警示文案时必须再记一条，完全相同的载荷不刷屏",async()=>{
 const nodes=domStub();const calls=[],logs=[];const side={side:"left"};
 const warning="另一臂处于断电状态，姿态不可信，本次运动的碰撞检查不可靠";
 const panel=panelFor(realState(),side,calls,logs);const op={id:91,arm:"left",stage:"homing",error:""};
 panel.update(realState({operation:op}));
 assert.equal(logs.length,1,JSON.stringify(logs));
 assert.ok(logs[0].includes("规划受控回到零位"),logs[0]);
 assert.ok(!logs[0].includes(warning),logs[0]);
 panel.update(realState({operation:{...op,error:warning}}));
 assert.equal(logs.length,2,JSON.stringify(logs));
 assert.ok(logs[1].includes(warning),logs[1]);
 assert.ok(logs[1].includes("规划受控回到零位"),logs[1]);
 panel.update(realState({operation:{...op,error:warning}}));
 assert.equal(logs.length,2,"完全相同的载荷不许重复记",JSON.stringify(logs));
 await tick();
});
