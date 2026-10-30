const speedText=value=>`${Number((value*1000).toFixed(2))} mm/s`;

export function jogSpeedDisplay(speed,remote,arm,fresh){
 const enabled=fresh&&remote?.collision_policy==='cap-50-v1'&&remote.collision_slowdown_limit===.5;
 const collision=remote?.collision?.[arm],scale=collision?.effective_scale;
 const live=enabled&&remote?.arm===arm&&['armed','active','stopping'].includes(remote.phase)&&collision?.fresh===true&&typeof scale==='number'&&Number.isFinite(scale)&&scale>=0&&scale<=1;
 return {
  request:speedText(speed),
  nearLimit:enabled?'≤'+speedText(speed*.5):'待更新/核验',
  collision:live?`${Number((scale*100).toFixed(1))}%`:'等待本次点动反馈',
  policy:!fresh?'50% 上限待连接或新鲜状态':enabled?'已启用 · 碰撞区最多 50%':'50% 上限待更新 Ubuntu'
 };
}
