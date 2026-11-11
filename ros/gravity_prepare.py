"""Read the actual driver/model and generate gravity controller files. No outputs."""
import hashlib
import json
from pathlib import Path
import re
import time
import xml.etree.ElementTree as ET

from gravity_export import export_model


def read_description(node, timeout=8):
    import rclpy
    from rcl_interfaces.srv import GetParameters
    client = node.create_client(GetParameters, '/robot_state_publisher/get_parameters')
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            raise ValueError('运行中的 robot_state_publisher 不可用')
        request = GetParameters.Request()
        request.names = ['robot_description']
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        result = future.result() if future.done() else None
        if result is None or len(result.values) != 1 or result.values[0].type != 4:
            raise ValueError('读取实机 robot_description 失败')
        return result.values[0].string_value
    finally:
        node.destroy_client(client)


def verify_driver(xml, source):
    robot = ET.fromstring(xml)
    child_links = {j.find('child').get('link') for j in robot.findall('joint')}
    roots = {link.get('name') for link in robot.findall('link')}-child_links
    if roots != {'world'}:
        raise ValueError('实机重力模型必须以物理向上的world坐标系为根')
    controls = robot.findall('ros2_control')
    if len(controls) != 2:
        raise ValueError('需要两个原始 OpenArmHW 硬件组件')
    prefixes = set()
    for control in controls:
        hardware = control.find('hardware')
        if hardware.findtext('plugin') != 'openarm_hardware/OpenArmHW':
            raise ValueError('当前驱动不是原始 OpenArmHW')
        parameters = {p.get('name'): p.text for p in hardware.findall('param')}
        prefix = parameters.get('arm_prefix')
        prefixes.add(prefix)
        if (parameters.get('arm_type') != 'v10' or parameters.get('can_fd', '').lower() != 'true'
                or parameters.get('can_interface') != {'left_': 'can0', 'right_': 'can1'}.get(prefix)):
            raise ValueError('驱动型号、CAN映射或CAN-FD与当前设备不匹配')
        joints = {j.get('name'): {i.get('name') for i in j.findall('command_interface')}
                  for j in control.findall('joint')}
        for index in range(1, 8):
            if not {'position', 'effort'}.issubset(joints.get('openarm_'+prefix+'joint'+str(index), set())):
                raise ValueError('缺少独立 position/effort 接口')
    if prefixes != {'left_', 'right_'}:
        raise ValueError('左右组件重复或缺失')
    compact = re.sub(r'\s+', '', source)
    if '{kp_[i],kd_[i],pos_commands_[i],vel_commands_[i],tau_commands_[i]}' not in compact:
        raise ValueError('未确认当前源代码直接把 effort 传给 MIT，请保留源文件核验')
    return hashlib.sha256(source.encode('utf8')).hexdigest()


def main():
    import rclpy
    root = Path(__file__).resolve().parent
    source_path = Path.home()/'openarm-official-compare/src/openarm_hardware/src/openarm_simple_hardware.cpp'
    rclpy.init()
    node = rclpy.create_node('openarm_gravity_prepare_readonly')
    try:
        xml = read_description(node)
        source_hash = verify_driver(xml, source_path.read_text(encoding='utf8'))
        model = export_model(xml)
        folder = root/'.gravity'
        folder.mkdir(exist_ok=True)
        model_path = folder/'model.json'
        model_path.write_text(json.dumps(model, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
        config = {'openarm_gravity': {'ros__parameters': {
            'model_path': str(model_path), 'expected_model_hash': model['urdf_sha256']}}}
        (folder/'controller.yaml').write_text(json.dumps(config, indent=2), encoding='utf8')
        (folder/'provenance.json').write_text(json.dumps(dict(
            prepared_at=time.time(), driver_source=str(source_path),
            driver_source_sha256=source_hash, urdf_sha256=model['urdf_sha256'],
            direction_assumption='URDF coordinates equal direct MIT coordinates; physical commissioning pending',
            commands_sent=0), indent=2), encoding='utf8')
        print('GRAVITY_PREPARED_READ_ONLY '+model['urdf_sha256'])
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
