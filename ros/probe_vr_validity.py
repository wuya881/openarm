"""Time the VR validity client at a fresh measured pose without commanding the robot."""
import threading
import time

import rclpy
from moveit_msgs.srv import GetStateValidity
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from vr_validity import check_validity_batch


def main():
    rclpy.init()
    node = rclpy.create_node('openarm_vr_readonly_latency')
    sample = []
    def receive(msg):
        age = (node.get_clock().now().nanoseconds - msg.header.stamp.sec * 10**9 - msg.header.stamp.nanosec) / 1e9
        if 0 <= age < .2 and len(msg.name) == len(msg.position) and len(msg.name) >= 14:
            sample[:] = [(time.monotonic()-age, msg)]
    node.create_subscription(JointState, '/joint_states', receive, qos_profile_sensor_data)
    client = node.create_client(GetStateValidity, '/check_state_validity')
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    try:
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('未发现 /check_state_validity')
        end = time.monotonic() + 3
        while not sample and time.monotonic() < end:
            time.sleep(.02)
        for count in (9, 18, 36):
            if not sample or time.monotonic() - sample[0][0] >= .2:
                raise RuntimeError('没有新鲜实机关节反馈')
            request = GetStateValidity.Request()
            request.robot_state.joint_state = sample[0][1]
            start = time.monotonic()
            try:
                check_validity_batch(client, [request] * count)
            except (ValueError, TimeoutError) as error:
                print(f'READ_ONLY {count} queries: {error}')
            else:
                print(f'READ_ONLY {count} queries: {1000*(time.monotonic()-start):.1f} ms')
    finally:
        rclpy.shutdown()
        spin.join()
        node.destroy_node()


if __name__ == '__main__':
    main()
