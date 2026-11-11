export function targetFromHand(anchor, current, tcp) {
  for (const vector of [anchor, current, tcp]) {
    if (!Array.isArray(vector) || vector.length !== 3 || !vector.every(Number.isFinite)) {
      throw new Error('Fresh three-dimensional tracking is required');
    }
  }
  const delta = [-(current[2] - anchor[2]), -(current[0] - anchor[0]), current[1] - anchor[1]];
  const scale = Math.min(0.2, 0.05 / (Math.hypot(...delta) || 1));
  return tcp.map((value, index) => value + delta[index] * scale);
}
export function robotPlacement(position,quaternion,sameDirection=false) {
  if(position.length!==3||quaternion.length!==4||![...position,...quaternion].every(Number.isFinite))throw Error('Headset pose unavailable');
  const [x,y,z,w]=quaternion;
  const yaw=Math.atan2(2*(w*y+x*z),1-2*(y*y+x*x));
  return {position:[position[0]-Math.sin(yaw)*1.35,position[1]-.8,position[2]-Math.cos(yaw)*1.35],yaw:yaw+(sameDirection?0:Math.PI)};
}

export function readOnlyRosMessage(message) {
  return (message.op === 'subscribe' && ['/joint_states','/openarm_web/status'].includes(message.topic)) ||
    (message.op === 'call_service' && message.service === '/openarm_web/get_status');
}
