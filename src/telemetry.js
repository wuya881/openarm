const fields=['position','velocity','effort'];
const labels={waiting:'等待 ROS 反馈',stale:'反馈已超过 2.5 秒未更新',missing:'ROS 未提供此项反馈'};

export class TelemetryPanel {
 constructor(feedback,getSide){
  this.feedback=feedback;this.getSide=getSide;
  this.rows=Array.from({length:7},(_,index)=>{
   const row=document.createElement('tr'),label=document.createElement('th');
   label.scope='row';label.textContent=`J${index+1}`;row.append(label);
   const cells=fields.map(field=>{const cell=document.createElement('td');cell.dataset.field=field;row.append(cell);return cell;});
   document.getElementById('joint-feedback-body').append(row);
   return {row,cells};
  });
  this.render();
 }
 render(now=Date.now()){
  const side=this.getSide(),arm=side==='left'?'左臂':'右臂';
  let live=0,stale=false;
  this.rows.forEach(({row,cells},index)=>{
   const name=`openarm_${side}_joint${index+1}`;row.dataset.joint=name;
   cells.forEach((cell,i)=>{
    const field=fields[i],sample=this.feedback.measurement(name,field,now);
    if(field==='position'&&sample.state==='live')live++;
    if(sample.state==='stale')stale=true;
    cell.dataset.state=sample.state;
    cell.textContent=sample.state==='live'?(sample.value*(field==='effort'?1:180/Math.PI)).toFixed(field==='effort'?2:1):sample.state==='missing'?'未提供':sample.state==='stale'?'已过期':'—';
    cell.title=sample.state==='live'?`ROS ${field} 反馈`:labels[sample.state];
   });
  });
  const state=document.getElementById('joint-feedback-status');
  state.textContent=`${arm} · ${live===7?'实时反馈':stale?'反馈过期':live?'部分反馈':'等待反馈'}`;
  state.dataset.state=live===7?'live':stale?'stale':'waiting';
  document.getElementById('joint-feedback-caption').textContent=`${arm} J1–J7 关节反馈`;
 }
}
