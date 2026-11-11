export const MODES=['numeric','jog'];

const LABELS={numeric:'关节 / XYZ 目标',jog:'笛卡尔点动'};

// Planning, an execution and a homing run each own the robot: no mode switch may land in that window.
export function canSwitchMode({busy=false,executing=false,homing=false}={}){
 return !busy&&!executing&&!homing;
}

// Only the selected input method is visible. Keep the hidden controls disabled too, so a stale
// pointer capture or a keyboard hold cannot reach the other method's controls.
export function modeControls(mode,{ready=false,inputLocked=false}={}){
 const active=ready&&!inputLocked,numeric=mode==='numeric',jog=mode==='jog';
 return {
  numeric:{inputs:active&&numeric,planJoint:active&&numeric,planXyz:active&&numeric,sync:active&&numeric},
  jog:{pad:active&&jog,rates:active&&jog,plan:active&&jog,reset:active&&jog,focus:active&&jog}
 };
}

export function modeLabel(mode){return LABELS[mode]??mode}

