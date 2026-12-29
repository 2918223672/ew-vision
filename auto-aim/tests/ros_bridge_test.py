"""End-to-end USB bridge check. All commands stay in a private ROS namespace on a PTY."""
import os
import pty
import signal
import struct
import subprocess
import sys
import tempfile
import time
import tty
from pathlib import Path

os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(60 + os.getpid() % 30))
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from auto_aim_interfaces.msg import VisionCommand
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from cboard_serial_test import master_frame

PKG = 'standard_robot_pp_ros2'
NS = '/ew_pty_test'
IMU = master_frame(2, struct.pack('<6f', 0.25, -0.5, 0.125, 1, 2, 3))
# Tracking keeps the friction wheels ready while fire remains a per-frame feeder gate.
TRACK = (-0.5, 0.25, 0, 1, 1)
HOLD = (0.0, 0.0, 0, 0, 2)
LOST = (0.0, 0.0, 0, 0, 0)
VEL = (1.25, -0.5, 0.25)
ZERO = (0.0, 0.0, 0.0)


def main(probe, directory):
    rclpy.init()
    node = rclpy.create_node('observer', namespace=NS)
    vel = node.create_publisher(Twist, 'cmd_vel', 1)
    vision = node.create_publisher(VisionCommand, 'auto_aim/vision_command', 1)
    imu, motion = [], []
    node.create_subscription(Imu, 'serial/imu', imu.append, 10)
    node.create_subscription(Twist, 'serial/robot_motion', motion.append, 10)
    link = Path(directory) / 'mock_acm'
    stream = bytearray()
    frames = []
    fds = []

    def connect():
        master, slave = pty.openpty()
        fds.extend([master, slave])
        tty.setraw(slave)
        os.set_blocking(master, False)
        link.symlink_to(os.ttyname(slave))
        stream.clear()
        return master

    master = connect()
    executable = Path(get_package_prefix(PKG)) / 'lib' / PKG / (PKG + '_node')
    config = Path(get_package_share_directory(PKG)) / 'config' / (PKG + '.yaml')
    # The production YAML is scoped to a node name. Give the test namespace only a PTY path.
    import yaml
    params = yaml.safe_load(config.read_text())[PKG]['ros__parameters']
    params['device_name'] = str(link)
    path = Path(directory) / 'params.yaml'
    path.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
    bridge = subprocess.Popen([str(executable), '--ros-args', '-r', '__ns:=' + NS,
                               '--params-file', str(path)])
    client = None

    def pump(seconds, nav=False, sample=None, feedback=IMU):
        deadline = time.monotonic() + seconds
        start = len(frames)
        while time.monotonic() < deadline:
            assert bridge.poll() is None, 'bridge died'
            if feedback:
                os.write(master, feedback)
            if nav:
                msg = Twist()
                msg.linear.x, msg.linear.y, msg.angular.z = VEL
                vel.publish(msg)
            if sample is not None:
                vision.publish(sample())
            rclpy.spin_once(node, timeout_sec=0.002)
            time.sleep(0.006)
            try:
                stream.extend(os.read(master, 65536))
            except BlockingIOError:
                pass
            while len(stream) >= 49:
                packet = bytes(stream[:49])
                del stream[:49]
                tick, = struct.unpack_from('<I', packet, 4)
                assert packet == master_frame(1, packet[8:47], tick), packet
                assert packet[20:36] == bytes(16)
                frames.append((struct.unpack_from('<3f', packet, 8),
                               struct.unpack_from('<ffBBB', packet, 36)))
        return frames[start:]

    def command(state=1, age=0, pitch=-0.5, fire=False):
        return VisionCommand(stamp_steady_ns=time.monotonic_ns()-age, state=state,
                             pitch=pitch, yaw=0.25, fire=fire)

    def expect(packets, velocity, visual):
        assert len(packets) >= 3 and all(p == (velocity, visual) for p in packets[-3:]), packets[-4:]

    try:
        deadline = time.monotonic() + 5
        while not (vel.get_subscription_count() and vision.get_subscription_count() and imu and frames):
            assert time.monotonic() < deadline, 'bridge discovery or IMU timeout'
            pump(0.04)
        expect(pump(0.08), ZERO, HOLD)
        assert imu[-1].angular_velocity.x == 3.0
        for frame_id in (8, 0x1e):
            motion.clear()
            pump(0.09, feedback=master_frame(frame_id, struct.pack('<3f', *VEL)))
            assert motion and motion[-1].linear.x == VEL[0]
        client = subprocess.Popen([probe, '--pty'])
        segment = []
        deadline = time.monotonic() + 6
        while client.poll() is None:
            assert time.monotonic() < deadline, 'adapter timeout'
            segment += pump(0.03, nav=True)
        assert client.returncode == 0
        for expected in (TRACK, HOLD, LOST):
            assert (VEL, expected) in segment, (expected, segment[-5:])
        expect(pump(0.18, nav=True), VEL, HOLD)
        # 五点导航中仅有速度时保持。视觉持续明确丢失才提供电控确认巡航所需的连续帧。
        lost = lambda: command(VisionCommand.LOST)
        expect(pump(0.08, nav=True, sample=lost), VEL, LOST)
        cruising = pump(0.22, nav=True, sample=lost)
        assert len(cruising) >= 30 and all(p == (VEL, LOST) for p in cruising)
        # 保持导航输入，视觉断流后必须撤销巡航。
        expect(pump(0.18, nav=True), VEL, HOLD)
        expect(pump(0.18, sample=command), ZERO, TRACK)
        expect(pump(0.18, nav=True, sample=command), VEL, TRACK)
        # Same-frame validation, stale source time, no stale vision after IMU loss.
        for invalid in (lambda: command(9), lambda: command(age=500_000_000),
                        lambda: command(pitch=float('nan')), lambda: command(2, fire=True)):
            expect(pump(0.065, nav=True, sample=invalid), VEL, HOLD)
        expect(pump(0.08, nav=True, sample=command), VEL, TRACK)
        bad = IMU[:-1] + bytes([IMU[-1] ^ 1])
        # Drain valid DDS samples already queued before injecting corrupt packets.
        pump(0.13, feedback=None)
        imu.clear()
        pump(0.02, sample=command, feedback=bad)
        malformed = master_frame(2, bytes(20)) + master_frame(2, struct.pack('<6f', *([float('nan')]*6)))
        expect(pump(0.16, sample=command, feedback=malformed), ZERO, HOLD)
        assert not imu, [(i.header.stamp, i.angular_velocity) for i in imu]
        expect(pump(0.1), ZERO, HOLD)
        expect(pump(0.1, nav=True, sample=command), VEL, TRACK)
        link.unlink()
        os.close(master)
        fds.remove(master)
        master = connect()
        deadline = time.monotonic() + 5
        while not (reconnected := pump(0.04, feedback=None)):
            assert time.monotonic() < deadline, 'reopen timeout'
        assert all(p == (ZERO, HOLD) for p in reconnected), reconnected[:4]
        expect(pump(1.15), ZERO, HOLD)
        expect(pump(0.1, nav=True, sample=command), VEL, TRACK)
        expect(pump(0.18), ZERO, HOLD)
        print('PASS: merged USB frames, state, CRC, IMU, independent timeout and reconnect', len(frames))
    finally:
        if client and client.poll() is None:
            client.kill()
            client.wait()
        bridge.send_signal(signal.SIGINT)
        for fd in fds:
            os.close(fd)
        try:
            bridge.wait(timeout=3)
        except subprocess.TimeoutExpired:
            bridge.kill()
            bridge.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as folder:
        main(sys.argv[1], folder)
