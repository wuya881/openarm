import test from 'node:test';
import assert from 'node:assert/strict';
import { frameMessage, WorkspaceLink } from './workspace_transport.mjs';

test('workspace emits the official target-ray frame contract, both hands and buttons',()=>{
  const transform={position:{x:.1,y:1,z:-.2},orientation:{x:0,y:0,z:0,w:1}};
  const buttons=Array.from({length:6},()=>({value:0,pressed:false}));buttons[1]={value:.9};buttons[4]={pressed:true};
  const session={visibilityState:'visible',inputSources:['left','right'].map(handedness=>({handedness,targetRaySpace:{},gamepad:{buttons,axes:[0,0,0,0]}}))};
  const frame={getPose:()=>({transform}),getViewerPose:()=>({transform})};
  const msg=frameMessage(session,{},frame,100,'space');
  assert.equal(msg.grip_left,.9);assert.equal(msg.button_x,true);assert.equal(msg.pose_right.y,1);
  assert.equal(msg.pose_reference.z,-.2);assert.equal(msg.visibility,'visible');
});
test('workspace uses data channel frames and a reliable session lifecycle',async()=>{
  const controls=[],frames=[];let stateHandler;
  const opened={adapter:true,onModelState:fn=>stateHandler=fn,onAdapterStatus:()=>{},onClose:()=>{},sendControl:v=>controls.push(v),sendFrame:v=>frames.push(v),close:()=>{}};
  const link=new WorkspaceLink({connect:async()=>opened,onState:()=>{}});
  await link.open();link.send({type:'frame'});link.close();
  assert.deepEqual(controls.map(x=>x.type),['session-start','session-end']);assert.equal(frames.length,1);
  assert.equal(link.connected,false);
});
test('late connection after cancellation is closed, never starts a session',async()=>{
  let finish;const controls=[];let closed=false;
  const link=new WorkspaceLink({connect:()=>new Promise(r=>finish=r)});
  const pending=link.open();link.close();
  finish({close:()=>closed=true,sendControl:v=>controls.push(v)});
  await assert.rejects(pending);assert.equal(closed,true);assert.equal(controls.length,0);
});
test('official Dora uses its own signaling path and does not need the ROS adapter',async()=>{
  const saved=globalThis.fetch, calls=[], controls=[], frames=[];
  try{
    globalThis.fetch=async (url,options)=>{
      calls.push([url,JSON.parse(options.body)]);return {ok:true,json:async()=>({sdp:'answer'})};
    };
    const link=new WorkspaceLink({connect:async ({signal,mode})=>{
      assert.equal(mode,'dora-probe');
      assert.equal(await signal('offer'),'answer');
      return {onClose:()=>{},sendControl:v=>controls.push(v),sendFrame:v=>frames.push(v),close:()=>{}};
    }});
    await link.open('dora-probe');
    link.send({type:'frame'});link.close();
    assert.deepEqual(calls,[['/dora/offer?openarm_mode=dora-probe',{sdp:'offer'}]]);
    assert.deepEqual(controls.map(v=>v.type),['session-start','session-end']);
    assert.equal(frames.length,1);
  }finally{globalThis.fetch=saved;}
});
test('simulation signaling is separate from the official real page',async()=>{
  const saved=globalThis.fetch;
  let offerUrl;
  try{
    globalThis.fetch=async url=>{
      offerUrl=url;
      return {ok:true,json:async()=>({sdp:'answer'})};
    };
    const link=new WorkspaceLink({connect:async ({signal})=>{
      assert.equal(await signal('offer'),'answer');
      return {adapter:true,onModelState(){},onAdapterStatus(){},onClose(){},sendControl(){},close(){}};
    }});
    await link.open('simulation');
    link.close();
    assert.equal(offerUrl,'/sim/offer?openarm_mode=simulation');
  }finally{globalThis.fetch=saved;}
});
test('cancelled official negotiation releases the workbench even if the peer is pending',async()=>{
  let aborted=false;
  const link=new WorkspaceLink({connect:({abortSignal})=>new Promise(()=>{
    abortSignal.addEventListener('abort',()=>{aborted=true;});
  })});
  const opening=link.open('dora-probe');
  link.close();
  await assert.rejects(opening,/取消/);
  assert.equal(aborted,true);
  assert.equal(link.connected,false);
});
