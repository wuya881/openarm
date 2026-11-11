"""Explicit low-scale gravity commissioning session with bounded heartbeat."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import signal
import time

from gravity_guard import GravityMonitor
from gravity_prepare import read_description

CONTROLLER = 'openarm_gravity'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scale', type=float, default=.1)
    args = parser.parse_args(argv)
    if not math.isfinite(args.scale) or not 0 < args.scale <= .25:
        parser.error('首版补偿比例必须在 (0,0.25] 内')
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from controller_manager_msgs.srv import ListControllers, SwitchController, ConfigureController
    from geometry_msgs.msg import WrenchStamped
    from std_msgs.msg import Float64MultiArray, String
    from std_srvs.srv import Trigger

    model = json.loads((Path(__file__).parent/'.gravity/model.json').read_text(encoding='utf8'))
    expected_hash = model['urdf_sha256']
    monitor = GravityMonitor()
    coordinator = {}
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('openarm_gravity_commissioning')
    publisher = node.create_publisher(WrenchStamped, '/openarm_gravity/scale', 1)
    activated = False
    last_stamp = 0
    coordinator_session = None

    def gravity_message(msg):
        try:
            label = msg.layout.dim[0].label if len(msg.layout.dim) == 1 else ''
            monitor.observe(msg.data, label, node.get_clock().now().nanoseconds/1e9, time.monotonic())
        except (ValueError, TypeError, IndexError):
            monitor.sample = None

    def robot_status(msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict):
                coordinator.clear()
                coordinator.update(value=value, at=time.monotonic())
        except (ValueError, TypeError):
            coordinator.clear()

    node.create_subscription(Float64MultiArray, '/openarm_gravity/status', gravity_message, 1)
    node.create_subscription(String, '/openarm_web/status', robot_status, 1)

    def spin(duration):
        end = time.monotonic()+duration
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=min(.02, max(0., end-time.monotonic())))

    def status(idle=False):
        if not coordinator or time.monotonic()-coordinator['at'] > .6:
            raise ValueError('网页协调器状态过期')
        state = coordinator['value']
        if state.get('model_hash') != expected_hash:
            raise ValueError('协调器模型已改变或未更新到重力适配版')
        if coordinator_session is not None and state.get('session') != coordinator_session:
            raise ValueError('协调器会话已重启，停止当前重力会话')
        if not state.get('ready') or state.get('error') or state.get('latched_error'):
            raise ValueError('实机协调器未就绪')
        if any(state.get('arms', {}).get(a, {}).get('state') != 'on' for a in ('left', 'right')):
            raise ValueError('双臂原位置控制器必须保持运行')
        if idle and (state.get('busy') or state.get('vr', {}).get('phase') != 'stopped'):
            raise ValueError('调节重力前先退出VR，等待停止核验')
        return state

    def call(kind, service, request, timeout=4.):
        client = node.create_client(kind, service)
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                raise ValueError('服务不可用 '+service)
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
            if not future.done() or future.result() is None:
                raise ValueError('服务响应超时 '+service)
            return future.result()
        finally:
            node.destroy_client(client)

    def command(scale):
        nonlocal last_stamp
        stamp = node.get_clock().now().nanoseconds
        if stamp <= last_stamp:
            raise ValueError('ROS时间没有前进，停止更新补偿')
        last_stamp = stamp
        message = WrenchStamped()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 10**9)
        message.header.frame_id = expected_hash
        message.wrench.force.x = scale
        publisher.publish(message)

    try:
        actual_hash = hashlib.sha256(read_description(node).encode('utf8')).hexdigest()
        if actual_hash != expected_hash:
            raise ValueError('运行中的URDF已变，请先重新prepare')
        spin(.5)
        coordinator_session = status(idle=True)['session']
        controllers = call(ListControllers, '/controller_manager/list_controllers', ListControllers.Request()).controller
        found = [c for c in controllers if c.name == CONTROLLER]
        if len(found) != 1 or found[0].state not in ('unconfigured', 'inactive'):
            raise ValueError('重力控制器必须已加载为inactive；若已运行，请先在原会话Ctrl+C清零')
        if found[0].type != 'openarm_web_gravity/GravityController':
            raise ValueError('同名重力控制器不是本次构建的插件，已拒绝激活')
        if found[0].state == 'unconfigured':
            request = ConfigureController.Request()
            request.name = CONTROLLER
            if not call(ConfigureController, '/controller_manager/configure_controller', request).ok:
                raise ValueError('重力控制器配置失败')
            controllers = call(ListControllers, '/controller_manager/list_controllers', ListControllers.Request()).controller
            found = [c for c in controllers if c.name == CONTROLLER]
            if len(found) != 1 or found[0].state != 'inactive':
                raise ValueError('配置后重力控制器状态不符')
        expected_interfaces = {name+'/effort' for name in model['effort_names']}
        required_interfaces = set(getattr(found[0], 'required_command_interfaces', []))
        if required_interfaces and required_interfaces != expected_interfaces:
            raise ValueError('重力控制器请求的effort接口不匹配')
        for arm in ('left', 'right'):
            name = arm+'_joint_trajectory_controller'
            matches = [c for c in controllers if c.name == name]
            required = {'openarm_'+arm+'_joint'+str(i)+'/position' for i in range(1, 8)}
            if len(matches) != 1 or matches[0].state != 'active' or set(matches[0].claimed_interfaces) != required:
                raise ValueError('原双臂JTC未独占完整position接口')
        request = SwitchController.Request()
        request.activate_controllers = [CONTROLLER]
        request.deactivate_controllers = []
        request.strictness = 2
        activated = True  # A timed-out activation can still have reached ROS.
        if not call(SwitchController, '/controller_manager/switch_controller', request).ok:
            raise ValueError('重力控制器激活失败')
        entries = call(ListControllers, '/controller_manager/list_controllers', ListControllers.Request()).controller
        own = [c for c in entries if c.name == CONTROLLER]
        if len(own) != 1 or own[0].state != 'active' or set(own[0].claimed_interfaces) != expected_interfaces:
            raise ValueError('未确认重力控制器仅占用十四个effort接口')
        spin(.1)
        stable = False
        start = time.monotonic()
        logged = 0.
        while rclpy.ok():
            status(idle=not stable)
            command(args.scale)
            spin(.04)
            if monitor.sample is None and time.monotonic()-start < .5:
                continue
            sample = monitor.current(time.monotonic(), expected_hash)
            if sample['health'] == 3:
                raise ValueError('重力控制器故障，正在渐变清零')
            if sample['health'] == 2 and abs(sample['applied']-args.scale) < .001:
                stable = True
            if not stable and time.monotonic()-start > 20:
                raise ValueError('重力渐变未在20秒内稳定')
            if time.monotonic()-logged > 1:
                logged = time.monotonic()
                print(('GRAVITY_STABLE' if stable else 'GRAVITY_RAMPING')+
                      f" scale={sample['applied']:.3f} max_tau={sample['maximum']:.3f} Nm", flush=True)
    except KeyboardInterrupt:
        print('Stopping VR and ramping gravity to zero...', flush=True)
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if activated:
            # Ask only the VR relay to stop. Position controllers continue holding.
            try:
                response = call(Trigger, '/openarm_web/vr_stop', Trigger.Request(), 1.)
                if not response.success:
                    raise ValueError('VR停止请求未被接受')
                stop_reply_at = time.monotonic()
                deadline = time.monotonic()+2
                while time.monotonic() < deadline:
                    command(args.scale)
                    spin(.04)
                    if (coordinator and coordinator['at'] >= stop_reply_at
                            and time.monotonic()-coordinator['at'] < .6
                            and not coordinator['value'].get('busy')
                            and coordinator['value'].get('vr', {}).get('phase') == 'stopped'):
                        break
                else:
                    print('VR stop unconfirmed; proceeding with fault ramp-down.', flush=True)
            except Exception as exc:
                print('VR stop acknowledgement unavailable: '+str(exc), flush=True)
            zero_confirmed = False
            end = time.monotonic()+12
            while rclpy.ok() and time.monotonic() < end:
                try:
                    command(0.)
                    spin(.05)
                    sample = monitor.current(time.monotonic(), expected_hash)
                    if sample['target'] == 0 and sample['maximum'] < 1e-7 and sample['applied'] < 1e-7:
                        zero_confirmed = True
                        break
                except ValueError:
                    spin(.05)
            if zero_confirmed:
                request = SwitchController.Request()
                request.activate_controllers = []
                request.deactivate_controllers = [CONTROLLER]
                request.strictness = 2
                try:
                    if not call(SwitchController, '/controller_manager/switch_controller', request).ok:
                        raise ValueError('controller remains active at zero')
                    print('GRAVITY_ZERO_CONFIRMED', flush=True)
                except Exception as exc:
                    print('Zero torque confirmed; gravity controller state unknown: '+str(exc), flush=True)
            else:
                print('GRAVITY_ZERO_UNCONFIRMED. Keep VR exited; inspect controller status.', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
