#!/usr/bin/env python3
"""Read the running demo's model/config and launch only two Servo nodes."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
from coordinator_core import require_mock
from servo_config import make_servo_config
from real_core import RealModel, validate_hardware, ARM_JOINTS, SERVO_JOINT_SPEED


def runtime_signature(root):
    digest=hashlib.sha256()
    for name in ('CMakeLists.txt','servo_node.cpp'):
        digest.update(name.encode('utf8')+b'\0')
        digest.update((Path(root)/'servo_runtime'/name).read_bytes())
    return digest.hexdigest()


def servo_runtime(root):
    root=Path(root)
    executable=root/'.servo-runtime-build/openarm_web_servo_node'
    stamp=root/'.servo-runtime-build/source.sha256'
    try:
        if executable.is_file() and os.access(str(executable),os.X_OK) and stamp.read_text().strip()==runtime_signature(root):
            return executable
    except (OSError,ValueError):pass
    raise RuntimeError('私有Servo未编译或版本不匹配。先执行 bash ~/openarm-web-ros/build-servo-runtime.sh；不会退回原崩溃启动器。')


def servo_entrypoint(root, real):
    if real:
        return [str(servo_runtime(root))]
    return ['ros2', 'run', 'moveit_servo', 'servo_node_main']


def verify_hardware(hardware, real=False):
    if real:
        validate_hardware(hardware)
        if any(h['state'] != 'active' for h in hardware):
            raise ValueError('Servo requires both arms powered: power on both arms first')
    else: require_mock(hardware)


def model_parameter_names(kind,call):
    request=kind.Request();request.prefixes=[];request.depth=0
    names=call(kind,'/move_group/list_parameters',request).result.names
    return [name for name in names if name in ('robot_description','robot_description_semantic')
            or name.startswith(('robot_description_kinematics.','robot_description_planning.'))]


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--real',action='store_true')
    args=parser.parse_args()
    entrypoint=servo_entrypoint(Path(__file__).resolve().parent, args.real)
    import yaml
    import rclpy
    from rclpy.node import Node
    from rcl_interfaces.srv import GetParameters,ListParameters
    from controller_manager_msgs.srv import ListHardwareComponents
    from ament_index_python.packages import get_package_share_directory
    rclpy.init(args=[]);node=Node('openarm_web_servo_setup');children=[]

    def call(kind,name,request):
        client=node.create_client(kind,name)
        try:
            if not client.wait_for_service(timeout_sec=5):raise RuntimeError('服务不可用：'+name)
            future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=8)
            if not future.done() or future.result() is None:raise RuntimeError('服务超时：'+name)
            return future.result()
        finally:node.destroy_client(client)

    def value(parameter):
        return {1:lambda:parameter.bool_value,2:lambda:parameter.integer_value,3:lambda:parameter.double_value,
                4:lambda:parameter.string_value,6:lambda:list(parameter.bool_array_value),7:lambda:list(parameter.integer_array_value),
                8:lambda:list(parameter.double_array_value),9:lambda:list(parameter.string_array_value)}[parameter.type]()

    try:
        hardware=call(ListHardwareComponents,'/controller_manager/list_hardware_components',ListHardwareComponents.Request()).component
        verify_hardware([{'name':item.name,'class_type':item.class_type,'state':item.state.label} for item in hardware],args.real)
        existing=[name for name,namespace in node.get_node_names_and_namespaces()]
        if any('openarm_web_servo_'+arm in existing for arm in ('left','right')):raise RuntimeError('Servo 已启动，请先停止旧 Servo 终端，避免重复发布')
        names=model_parameter_names(ListParameters,call)
        req=GetParameters.Request();req.names=names
        values=call(GetParameters,'/move_group/get_parameters',req).values
        parameters={name:value(item) for name,item in zip(names,values) if item.type in (1,2,3,4,6,7,8,9)}
        xml=parameters.get('robot_description','');srdf=parameters.get('robot_description_semantic','')
        if not ('openarm_v1.0' in xml or 'v10.urdf' in xml):raise RuntimeError('必须先启动 OpenArm 1.0 demo')
        if args.real:
            model=RealModel(xml)
            for joints in ARM_JOINTS.values():
                for name in joints:
                    key='robot_description_planning.joint_limits.'+name
                    parameters[key+'.has_velocity_limits']=True
                    parameters[key+'.max_velocity']=min(model.limits[name][2],parameters.get(key+'.max_velocity',SERVO_JOINT_SPEED),SERVO_JOINT_SPEED)
        if any(arm+'_arm' not in srdf for arm in ('left','right')):raise RuntimeError('缺少双臂 SRDF 规划组')
        root=ET.fromstring(xml)
        if not any(link.attrib.get('name')=='world' for link in root.findall('link')):raise RuntimeError('官方 world 坐标系不存在')
        prefix=Path(get_package_share_directory('moveit_servo'))
        template=yaml.safe_load((prefix/'config/panda_simulated_config.yaml').read_text())
        if 'moveit_servo' in template:template=template['moveit_servo']
        required=('move_group_name','planning_frame','ee_frame_name','command_out_topic','incoming_command_timeout')
        if not all(name in template for name in required):raise RuntimeError('安装包配置与 Humble 合同不匹配，请提供默认配置')
        with tempfile.TemporaryDirectory(prefix='openarm-web-servo-') as directory:
            for arm in ('left','right'):
                params=dict(parameters);params['use_sim_time']=False
                params['moveit_servo']=make_servo_config(template,arm)
                file=Path(directory)/(arm+'.yaml');file.write_text(yaml.safe_dump({'/**':{'ros__parameters':params}},allow_unicode=True),encoding='utf-8')
                command=entrypoint+['--ros-args','-r','__node:=openarm_web_servo_'+arm,'--params-file',str(file),
                         '-r','monitored_planning_scene:=/monitored_planning_scene','-r','planning_scene:=/monitored_planning_scene']
                children.append(subprocess.Popen(command,start_new_session=True))
            print('正在启动双臂 Servo，请等待左右节点就绪。请保持本终端运行。',flush=True)
            print(json.dumps({'mode':'real' if args.real else 'mock','frame':'world','output':'coordinator relay','arms':['left','right']}),flush=True)
            while all(child.poll() is None for child in children):time.sleep(0.5)
            raise RuntimeError('Servo 进程退出，请保留终端错误输出；网页点动将锁定')
    except KeyboardInterrupt:pass
    finally:
        for child in children:
            if child.poll() is None:os.killpg(child.pid,signal.SIGINT)
        for child in children:
            try:child.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGTERM)
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
