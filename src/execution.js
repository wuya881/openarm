export class Cancellation {
  constructor(sendStop) { this.sendStop=sendStop; this.finish(); }
  begin(id) { this.id=id; this.requested=false; }
  request() { if(this.id) { this.requested=true; this.sendStop(this.id); } }
  retry(id) { if(this.requested && this.id===id) this.sendStop(id); }
  finish() { this.id=null; this.requested=false; }
}

export function validateBridge(response) {
  const value = response.values?.[0];
  if (value?.type !== 1 || value.bool_value !== true) {
    throw Error('rosbridge 未启用动作线程，请使用 send_action_goals_in_new_thread:=true 重启 rosbridge');
  }
}

export function hardwareMode(components) {
  const expected=['openarm_left_hardware_interface','openarm_right_hardware_interface'];
  if(components.length!==2||!expected.every(name=>components.filter(c=>c.name===name).length===1))throw Error('未确认完整的 OpenArm 双臂硬件');
  if(components.every(c=>c.class_type==='mock_components/GenericSystem'))return 'mock';
  // Identification is separate from per-arm movement permission: an inactive
  // component is the normal result of powering that arm off through the adapter.
  if(components.every(c=>c.class_type==='openarm_hardware/OpenArmHW'&&['active','inactive'].includes(c.state?.label)))return 'real';
  throw Error('硬件类型混用、生命周期异常或不是已支持的 OpenArm 驱动');
}

export function executionOutcome(message) {
  if (message.result && message.status === 4 && message.values?.error_code?.val === 1) return 'success';
  if (message.result && (message.status === 5 || message.values?.error_code?.val === -7)) return 'canceled';
  return 'failed';
}
