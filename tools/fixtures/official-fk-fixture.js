// Independent test FK: read the installed official joint transforms, without meshes or ROS.
import {readFileSync} from 'node:fs';
import {Matrix4,Quaternion,Vector3,Euler} from 'three';

export function officialFixture(arm,angles){
 const xml=readFileSync(new URL('../../public/model/openarm.urdf',import.meta.url),'utf8').replace(/<!--[\s\S]*?-->/g,'');
 const attr=(text,name,fallback='')=>text.match(new RegExp(`${name}="([^"]*)"`))?.[1]??fallback;
 const tag=(text,name)=>text.match(new RegExp(`<${name}\\s+([^>]*)`))?.[1]??'';
 const vector=text=>new Vector3(...text.trim().split(/\s+/).map(Number));
 const joints=[...xml.matchAll(/<joint\s+([^>]*\btype="[^"]+"[^>]*)>([\s\S]*?)<\/joint>/g)].map(([,head,body])=>{
  const origin=tag(body,'origin'),rpy=vector(attr(origin,'rpy','0 0 0'));
  return {name:attr(head,'name'),type:attr(head,'type'),child:attr(tag(body,'child'),'link'),parent:attr(tag(body,'parent'),'link'),
   transform:new Matrix4().compose(vector(attr(origin,'xyz','0 0 0')),new Quaternion().setFromEuler(new Euler(rpy.x,rpy.y,rpy.z,'ZYX')),new Vector3(1,1,1)),
   axis:vector(attr(tag(body,'axis'),'xyz','1 0 0')),lower:Number(attr(tag(body,'limit'),'lower','0')),upper:Number(attr(tag(body,'limit'),'upper','0'))};
 });
 const names=Array.from({length:7},(_,i)=>`openarm_${arm}_joint${i+1}`);
 const actual=Object.fromEntries(names.map((n,i)=>[n,angles[i]]));
 const limits=Object.fromEntries(names.map(n=>{const j=joints.find(j=>j.name===n);return [n,{lower:j.lower,upper:j.upper}];}));
 const chain=[];let child=`openarm_${arm}_hand_tcp`;
 while(joints.some(j=>j.child===child)){const joint=joints.find(j=>j.child===child);chain.unshift(joint);child=joint.parent;}
 const evaluate=values=>{
  const matrix=new Matrix4();
  for(const j of chain){matrix.multiply(j.transform);if(j.type==='revolute')matrix.multiply(new Matrix4().makeRotationAxis(j.axis,values[j.name]??0));}
  const position=new Vector3().setFromMatrixPosition(matrix).toArray(),q=new Quaternion().setFromRotationMatrix(matrix);
  return {position,orientation:{x:q.x,y:q.y,z:q.z,w:q.w}};
 };
 return {names,actual,limits,evaluate};
}
