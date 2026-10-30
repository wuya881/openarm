import {hardwareMode, validateBridge} from './execution.js';

const jointAttributes = [
 ['parent', 'link', '', false], ['child', 'link', '', false],
 ['origin', 'xyz', '0 0 0', true], ['origin', 'rpy', '0 0 0', true],
 ['axis', 'xyz', '1 0 0', true], ['limit', 'lower', '0', true], ['limit', 'upper', '0', true],
 ['mimic', 'joint', '', false], ['mimic', 'multiplier', '1', true], ['mimic', 'offset', '0', true]
];

function verifyJointModel(localRoot, liveRoot) {
 const joints = root => [...root.children].filter(element => element.tagName === 'joint');
 const localJoints = joints(localRoot), liveJoints = joints(liveRoot);
 if (liveJoints.length !== localJoints.length) throw Error('ROS 与网页关节数量不同，请更新模型');
 for (const local of localJoints) {
  const name = local.getAttribute('name');
  const live = liveJoints.find(joint => joint.getAttribute('name') === name);
  if (!live || live.getAttribute('type') !== local.getAttribute('type')) throw Error('ROS 与网页关节结构不同：' + name);
  for (const [tag, attribute, fallback, numeric] of jointAttributes) {
   const value = joint => joint.querySelector(':scope > ' + tag)?.getAttribute(attribute) ?? fallback;
   const liveValue = value(live), localValue = value(local);
   if (numeric) {
    const actual = liveValue.trim().split(/\s+/).map(Number);
    const expected = localValue.trim().split(/\s+/).map(Number);
    if (actual.length !== expected.length || actual.some((number, index) =>
     !Number.isFinite(number) || !Number.isFinite(expected[index]) || Math.abs(number - expected[index]) > 1e-5)) {
     throw Error('ROS 与网页坐标或限位不同：' + name);
    }
   } else if (liveValue !== localValue) {
    throw Error('ROS 与网页装配关系不同：' + name);
   }
  }
 }
}

export async function verifyRobot(ros, localRoot) {
 validateBridge(await ros.call('/rosbridge_websocket/get_parameters', {names: ['send_action_goals_in_new_thread']}));
 const [urdf, hardware, semantic] = await Promise.all([
  ros.call('/robot_state_publisher/get_parameters', {names: ['robot_description']}),
  ros.call('/controller_manager/list_hardware_components'),
  ros.call('/move_group/get_parameters', {names: ['robot_description_semantic']})
 ]);
 const xml = urdf.values?.[0]?.string_value ?? '';
 if (!xml.includes('openarm_v1.0') && !xml.includes('v10.urdf')) throw Error('ROS 当前不是 1.0，请切换 arm_type:=v1.0');
 const mode = hardwareMode(hardware.component ?? []);
 const liveRoot = new DOMParser().parseFromString(xml, 'application/xml').documentElement;
 verifyJointModel(localRoot, liveRoot);
 const srdf = semantic.values?.[0]?.string_value ?? '';
 if (!srdf.includes('left_arm') || !srdf.includes('right_arm')) throw Error('MoveIt 双臂规划组不存在');
 return {mode, srdf};
}
