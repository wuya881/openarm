// OpenArm v1 measured-state display, in the official WebXR frame loop.
// No actuator path. Meshes derive from Apache-2.0 enactic/openarm_description.
export const rosToXR = ([x,y,z]) => [-y,z,-x];
export function measuredAge(message,now=performance.now()) {
  const echo=message?.headset_time_ms;
  return Number.isFinite(echo)&&echo>=0&&echo<=now&&Number.isFinite(message.age_ms)&&message.age_ms>=0
    ? message.age_ms+now-echo : Infinity;
}
const identity=()=>[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];
export function multiply(a,b) {
  const m=Array(16).fill(0);
  for(let c=0;c<4;c++)for(let r=0;r<4;r++)for(let k=0;k<4;k++)m[c*4+r]+=a[k*4+r]*b[c*4+k];
  return m;
}
function rotation(axis,angle) {
  const n=Math.hypot(...axis),[x,y,z]=axis.map(v=>v/n),c=Math.cos(angle),s=Math.sin(angle),t=1-c;
  return [t*x*x+c,t*x*y+s*z,t*x*z-s*y,0,t*x*y-s*z,t*y*y+c,t*y*z+s*x,0,t*x*z+s*y,t*y*z-s*x,t*z*z+c,0,0,0,0,1];
}
function origin(xyz,rpy) {
  const m=multiply(rotation([0,0,1],rpy[2]),multiply(rotation([0,1,0],rpy[1]),rotation([1,0,0],rpy[0])));
  m[12]=xyz[0];m[13]=xyz[1];m[14]=xyz[2];return m;
}
export function forwardKinematics(joints,positions) {
  const links={world:identity()};let pending=[...joints];
  for(let pass=0;pending.length && pass<joints.length;pass++) {
    const next=[];
    for(const joint of pending) {
      if(!links[joint.parent]){next.push(joint);continue;}
      const q=joint.mimic ? (positions[joint.mimic.joint]??0)*joint.mimic.multiplier+joint.mimic.offset : positions[joint.name]??0;
      let local=origin(joint.xyz,joint.rpy);
      if(joint.type==='revolute'||joint.type==='continuous')local=multiply(local,rotation(joint.axis,q));
      if(joint.type==='prismatic'){const move=identity();for(let i=0;i<3;i++)move[12+i]=joint.axis[i]*q;local=multiply(local,move);}
      links[joint.child]=multiply(links[joint.parent],local);
    }
    pending=next;
  }
  return links;
}
export class ModelState {
  constructor(required){this.required=required;this.positions={};this.at=-Infinity;this.complete=false;}
  accept(message,now=performance.now()) {
    const p=message?.positions;
    if(!p||typeof p!=='object'||Array.isArray(p)||Object.keys(p).length>128 ||
       !Object.values(p).every(v=>typeof v==='number'&&Number.isFinite(v)&&Math.abs(v)<10) ||
       !Number.isFinite(message.age_ms)||message.age_ms<0||message.age_ms>600)return false;
    this.positions={...p};this.at=now-message.age_ms;
    this.complete=message.complete===true && this.required.every(j=>Number.isFinite(p[j]));return true;
  }
  status(now=performance.now()) {
    if(this.at===-Infinity)return 'waiting';
    if(now-this.at>600)return 'stale';
    return this.complete?'live':'incomplete';
  }
}
const vertex=`attribute vec3 a_position; attribute vec3 a_normal;
uniform mat4 u_model; uniform mat4 u_view; uniform mat4 u_projection;
varying float v_light;
void main(){vec3 normal=normalize(mat3(u_model)*a_normal);v_light=.45+.55*abs(dot(normal,normalize(vec3(.4,.8,.5))));gl_Position=u_projection*u_view*u_model*vec4(a_position,1.);}`;
const fragment=`precision mediump float;uniform vec3 u_color;varying float v_light;void main(){gl_FragColor=vec4(u_color*v_light,1.);}`;
function shader(gl,type,source){const s=gl.createShader(type);gl.shaderSource(s,source);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));return s;}

export function createRobotModel({clears=true}={}) {
  let data=null,gl=null,program=null,meshes={},anchor=null,error=null;
  const required=['left','right'].flatMap(side=>Array.from({length:7},(_,i)=>`openarm_${side}_joint${i+1}`));
  const state=new ModelState(required);
  const loading=fetch('./official_robot_model.json').then(r=>{if(!r.ok)throw Error('model HTTP '+r.status);return r.json();}).then(model=>{data=model;}).catch(e=>{error=e.message;});
  const uniforms={};let pos,normal;
  function upload() {
    if(!data||!gl||Object.keys(meshes).length)return;
    for(const [name,vertices] of Object.entries(data.meshes)) {
      const interleaved=[];
      for(let i=0;i<vertices.length;i+=9) {
        const a=vertices.slice(i,i+3),b=vertices.slice(i+3,i+6),c=vertices.slice(i+6,i+9);
        const u=b.map((v,k)=>v-a[k]),v=c.map((v,k)=>v-a[k]);
        const n=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]],len=Math.hypot(...n)||1;
        for(const point of [a,b,c])interleaved.push(...point,...n.map(v=>v/len));
      }
      const buffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(interleaved),gl.STATIC_DRAW);
      meshes[name]={buffer,count:vertices.length/3};
    }
  }
  return {
    accept(message){
      // Include reliable-channel delay: queued old measurements cannot look live.
      state.accept({...message,age_ms:measuredAge(message)});
    },
    reset(){anchor=null;},
    status(){
      if(error)return '模型加载失败：'+error;
      if(!data)return '正在加载 OpenArm v1 模型';
      const s=state.status();
      const grip=['left','right'].every(side=>Number.isFinite(state.positions[`openarm_${side}_finger_joint1`]));
      return {waiting:'等待实测关节（灰色为参考姿态）',stale:'关节状态过期（灰色为最后姿态）',incomplete:'关节数据不完整（灰色为参考姿态）',live:'实测关节状态'}[s]+(s==='live'&&!grip?'；夹爪无反馈':'')+' · 预置v1模型，版本未校验 · 前方预览';
    },
    attach(context){
      gl=context;program=gl.createProgram();gl.attachShader(program,shader(gl,gl.VERTEX_SHADER,vertex));gl.attachShader(program,shader(gl,gl.FRAGMENT_SHADER,fragment));gl.linkProgram(program);
      if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));
      pos=gl.getAttribLocation(program,'a_position');normal=gl.getAttribLocation(program,'a_normal');
      for(const name of ['model','view','projection','color'])uniforms[name]=gl.getUniformLocation(program,'u_'+name);
    },
    render(session,space,frame){
      if(!gl)return;
      const layer=session.renderState.baseLayer;
      gl.bindFramebuffer(gl.FRAMEBUFFER,layer.framebuffer);gl.depthMask(true);
      if(clears){gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);}
      const pose=frame.getViewerPose(space);if(!pose||!data)return;
      upload();
      if(!anchor){
        // Room-fixed at first tracked viewer pose, 1.35m in front; base .8m below eyes.
        // ROS X forward/Y left/Z up maps into XR -Z/-X/+Y. Face the model toward viewer.
        const p=pose.transform.position,q=pose.transform.orientation;
        const yaw=Math.atan2(2*(q.w*q.y+q.x*q.z),1-2*(q.y*q.y+q.x*q.x));
        anchor=origin([p.x-Math.sin(yaw)*1.35,p.y-.8,p.z-Math.cos(yaw)*1.35],[0,yaw+Math.PI,0]);
        const basis=[0,0,-1,0,-1,0,0,0,0,1,0,0,0,0,0,1];anchor=multiply(anchor,basis);
      }
      const links=forwardKinematics(data.joints,state.positions),live=state.status()==='live';
      gl.useProgram(program);gl.enable(gl.DEPTH_TEST);gl.depthFunc(gl.LEQUAL);gl.disable(gl.CULL_FACE);gl.disable(gl.BLEND);
      gl.enableVertexAttribArray(pos);gl.enableVertexAttribArray(normal);
      for(const view of pose.views){
        const viewport=layer.getViewport(view);gl.viewport(viewport.x,viewport.y,viewport.width,viewport.height);
        gl.uniformMatrix4fv(uniforms.view,false,view.transform.inverse.matrix);gl.uniformMatrix4fv(uniforms.projection,false,view.projectionMatrix);
        for(const visual of data.visuals){
          if(!links[visual.link])continue;
          const mesh=meshes[visual.mesh],scale=identity();visual.scale.forEach((v,i)=>scale[i*5]=v);
          const model=multiply(anchor,multiply(links[visual.link],multiply(origin(visual.xyz,visual.rpy),scale)));
          gl.uniformMatrix4fv(uniforms.model,false,model);
          const gripper=visual.link.includes('finger')||visual.link.endsWith('_hand');
          const side=visual.link.startsWith('openarm_left_')?'left':'right';
          const measured=!gripper||Number.isFinite(state.positions[`openarm_${side}_finger_joint1`]);
          const color=live&&measured?(visual.link.includes('left')?[.15,.75,.95]:visual.link.includes('right')?[1,.55,.17]:[.7,.74,.8]):[.45,.45,.45];
          gl.uniform3fv(uniforms.color,color);gl.bindBuffer(gl.ARRAY_BUFFER,mesh.buffer);gl.vertexAttribPointer(pos,3,gl.FLOAT,false,24,0);gl.vertexAttribPointer(normal,3,gl.FLOAT,false,24,12);gl.drawArrays(gl.TRIANGLES,0,mesh.count);
        }
      }
      gl.disableVertexAttribArray(pos);gl.disableVertexAttribArray(normal);
    },
    close(){for(const mesh of Object.values(meshes))gl?.deleteBuffer(mesh.buffer);meshes={};if(program)gl.deleteProgram(program);gl=null;anchor=null;},
    loading,
  };
}
