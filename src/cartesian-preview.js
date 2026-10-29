import {startChanged} from './motion.js';
import {solveCartesianPreview} from './local-cartesian-ik.js';

// Synchronous geometry only: no network request, controller or execution callback.
export class CartesianPreview {
 constructor({context,evaluate,apply,report=()=>{}}){Object.assign(this,{context,evaluate,apply,report});this.seed=null;this.identity=null;}
 clear(){this.seed=null;this.identity=null;this.report('');}
 update(goal){
  const context=this.context();
  if(!context.ready||!context.editing||!context.anchor||startChanged(context.anchor,context.actual))return false;
  const identity=JSON.stringify([context.arm,context.session,context.generation]);
  if(identity!==this.identity){this.seed=null;this.identity=identity;}
  try{
   const result=solveCartesianPreview({arm:context.arm,goal,seed:{...context.actual,...this.seed},
    anchor:context.anchor,limits:context.limits,evaluate:this.evaluate});
   if(!Number.isFinite(result.positionError)||result.positionError>.0005||result.orientationError>.02)
    throw Error('当前姿态无法保持朝向到达目标，请反向调整或减小偏移');
   this.seed=result.values;this.apply(result.values);this.report('整臂虚影已更新 · 点击“规划虚影位置”后再执行');
   return result;
  }catch(error){this.report('虚影保留上次可达姿态：'+error.message);return false;}
 }
}
