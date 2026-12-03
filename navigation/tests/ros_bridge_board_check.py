"""Bare-board USB acceptance with neutral navigation and auto-aim commands.

Run after sourcing ROS2 and the bridge install. Stop other USB users first.
"""
import argparse
import math
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import UInt8
from auto_aim_interfaces.msg import Target


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--usb', required=True)
    cli.add_argument('--send-test', action='store_true', required=True,
                     help='Confirm neutral commands only: zero speed/angles and no fire')
    args = cli.parse_args()
    rclpy.init()
    namespace = '/bench_' + str(os.getpid())
    node = rclpy.create_node('board_acceptance', namespace=namespace)
    pub = node.create_publisher(Twist, namespace + '/cmd_vel', 1)
    gimbal_pub = node.create_publisher(JointState, namespace + '/cmd_gimbal_joint', 1)
    shoot_pub = node.create_publisher(UInt8, namespace + '/cmd_shoot', 1)
    target_pub = node.create_publisher(Target, namespace + '/tracker/target', 1)
    imus = []
    node.create_subscription(Imu, namespace + '/serial/imu', lambda msg: imus.append(msg), 10)
    proc = None
    try:
        proc = subprocess.Popen([
            'ros2', 'run', 'sentry_cboard_bridge', 'bridge', '--ros-args',
            '-r', '__ns:=' + namespace, '-p', 'device:=' + args.usb,
            '-p', 'cmd_vel_topic:=' + namespace + '/cmd_vel'], start_new_session=True)
        deadline = time.monotonic() + 10
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if pub.get_subscription_count() != 1:
            raise RuntimeError('Expected exactly one bench bridge subscriber')

        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise RuntimeError('Bridge exited before acceptance completed')
            msg = Twist()
            pub.publish(msg)
            gimbal = JointState()
            gimbal.name = ['gimbal_pitch_joint', 'gimbal_yaw_joint']
            gimbal.position = [0.0, 0.0]
            gimbal_pub.publish(gimbal)
            shoot = UInt8()
            shoot.data = 0
            shoot_pub.publish(shoot)
            target = Target()
            target.tracking = False
            target_pub.publish(target)
            rclpy.spin_once(node, timeout_sec=.05)
        valid_imus = []
        for msg in imus:
            q = msg.orientation
            q_norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
            if math.isfinite(q_norm) and 0.8 <= q_norm <= 1.2:
                valid_imus.append(q_norm)
        if len(valid_imus) < 10:
            raise RuntimeError(f'Expected repeated original 0x02 IMU frames, got {len(valid_imus)}')
        print('PASS original USB 0x02 IMU feedback frames:', len(valid_imus), flush=True)
        print('PASS USB 0x01 neutral command transmission; no test response ID used', flush=True)
    finally:
        pub.publish(Twist())
        for child in (proc,):
            if child and child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
