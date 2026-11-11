// Workbench transport: use the official WebRTC channels, never HTTP motion polling.
function pose(transform){
  const {position:p,orientation:q}=transform;
  return {x:p.x,y:p.y,z:p.z,qx:q.x,qy:q.y,qz:q.z,qw:q.w};
}
export function frameMessage(session,space,frame,time,spaceID){
  const result={type:'frame',time,space_id:spaceID,visibility:session.visibilityState};
  const viewer=frame.getViewerPose(space);if(viewer)result.pose_reference=pose(viewer.transform);
  for(const input of session.inputSources){
    const side=input.handedness;if(!['left','right'].includes(side))continue;
    const tracked=frame.getPose(input.targetRaySpace,space);
    if(!tracked)continue;
    result['pose_'+side]=pose(tracked.transform);
    const buttons=input.gamepad?.buttons||[];
    result['grip_'+side]=buttons[1]?.value??0;
    result['trigger_'+side]=buttons[0]?.value??0;
    const axes=input.gamepad?.axes;
    if(axes?.length>=2)result['joystick_'+side]=Array.from(axes);
    if(side==='left'){result.button_x=buttons[4]?.pressed===true;result.button_y=buttons[5]?.pressed===true;}
    else {result.button_a=buttons[4]?.pressed===true;result.button_b=buttons[5]?.pressed===true;}
  }
  return result;
}
export class WorkspaceLink {
  constructor({connect,onState=()=>{},onStatus=()=>{},onClose=()=>{}}={}){
    this.connect=connect|| (async ({prefix,...options})=>(await import(prefix+'/connection.js')).connect(options));
    this.onState=onState;this.onStatus=onStatus;this.onClose=onClose;
    this.epoch=0;this.connection=null;this.connected=false;this.pending=null;
  }
  async open(mode='preview'){
    if(!['simulation','real','preview','dora-probe'].includes(mode))throw Error('未知控制模式');
    const official=mode==='dora-probe';
    const prefix=official?'/dora':mode==='simulation'?'/sim':'';
    const epoch=++this.epoch;
    const controller=official?new AbortController():null;
    const abortSignal=controller?.signal;
    this.pending=controller;
    const negotiation=this.connect({mode,prefix,abortSignal,signal:async sdp=>{
      const response=await fetch(prefix+'/offer?openarm_mode='+mode,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({sdp}),signal:abortSignal});
      if(!response.ok)throw Error('头显连接失败 HTTP '+response.status);
      return (await response.json()).sdp;
    }}).then(opened=>{
      if(abortSignal?.aborted){opened.close();throw Error('官方 Dora 连接已取消');}
      return opened;
    });
    let opened;
    if(official){
      const timer=setTimeout(()=>controller.abort(),12000);
      const cancelled=new Promise((_,reject)=>abortSignal.addEventListener('abort',()=>reject(Error('官方 Dora 连接取消或超时')),{once:true}));
      try{opened=await Promise.race([negotiation,cancelled]);}
      catch(error){controller.abort();throw error;}
      finally{clearTimeout(timer);if(this.pending===controller)this.pending=null;}
    }else opened=await negotiation;
    if(epoch!==this.epoch){opened.close();throw Error('已取消头显连接');}
    if(!official&&!opened.adapter){opened.close();throw Error('请更新官方 XR 适配服务');}
    this.connection=opened;this.connected=true;
    if(!official){opened.onModelState(this.onState);opened.onAdapterStatus(this.onStatus);}
    opened.onClose(()=>{if(epoch===this.epoch){this.connected=false;this.onClose();}});
    opened.sendControl({type:'session-start'});
  }
  send(message){if(this.connected)this.connection.sendFrame(message);}
  close(){
    ++this.epoch;
    this.pending?.abort();this.pending=null;
    const previous=this.connection;this.connection=null;this.connected=false;
    if(previous){previous.sendControl({type:'session-end'});previous.close();}
  }
}
