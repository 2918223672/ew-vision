"""Run after colcon build + source install; real ROS2 node over a virtual USB port."""
import os
import math
import pathlib
import pty
import select
import signal
import struct
import subprocess
import sys
import time
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'ros2/sentry_cboard_bridge'))
from sentry_cboard_bridge.wire import Parser,pack
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState, Imu
from std_msgs.msg import UInt8
from auto_aim_interfaces.msg import Target

master,slave=pty.openpty()
proc=None
rclpy.init()
node=rclpy.create_node('bridge_pty_test')
pub=node.create_publisher(Twist,'/test_nav_cmd',1)
gimbal_pub=node.create_publisher(JointState,'/cmd_gimbal_joint',1)
shoot_pub=node.create_publisher(UInt8,'/cmd_shoot',1)
target_pub=node.create_publisher(Target,'/tracker/target',1)
imus=[]
node.create_subscription(Imu,'/serial/imu',lambda m:imus.append(m),10)
parser=Parser()
try:
    proc=subprocess.Popen(['ros2','run','sentry_cboard_bridge','bridge','--ros-args',
                           '-p','device:='+os.ttyname(slave),'-p','cmd_vel_topic:=/test_nav_cmd'],
                          stdout=subprocess.PIPE,stderr=subprocess.STDOUT,start_new_session=True)
    deadline=time.monotonic()+8
    while pub.get_subscription_count()==0 and time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.05)
    assert pub.get_subscription_count()==1,'bridge subscription missing'
    deadline=time.monotonic()+3
    while (gimbal_pub.get_subscription_count()!=1 or shoot_pub.get_subscription_count()!=1 or
           target_pub.get_subscription_count()!=1) and time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.05)
    assert (gimbal_pub.get_subscription_count(),shoot_pub.get_subscription_count(),
            target_pub.get_subscription_count())==(1,1,1),'auto-aim topic subscriptions missing'
    frames=[]; deadline=time.monotonic()+1
    while time.monotonic()<deadline:
        msg=Twist(); pub.publish(msg)
        gimbal=JointState(); gimbal.name=['gimbal_pitch_joint','gimbal_yaw_joint']; gimbal.position=[.05,-.06]
        gimbal_pub.publish(gimbal)
        shoot=UInt8(); shoot.data=0; shoot_pub.publish(shoot)
        target=Target(); target.tracking=True; target_pub.publish(target)
        if select.select([master],[],[],.01)[0]: frames.extend(parser.feed(os.read(master,4096)))
        os.write(master,pack(2,124,struct.pack('<6f',0,0,0,0,0,0)))
        rclpy.spin_once(node,timeout_sec=.01)
    assert frames and all(f[0]==1 and len(f[2])==39 for f in frames),'USB command frame missing'
    payload=frames[-1][2]
    assert struct.unpack('<3f',payload[:12])==(0,0,0),'unexpected nonzero navigation command'
    angles=struct.unpack('<2f',payload[28:36])
    assert math.isclose(angles[0],.05,abs_tol=1e-6) and math.isclose(angles[1],-.06,abs_tol=1e-6),'auto-aim gimbal fields missing'
    assert payload[36:]==bytes((0,0,1)),'shoot/friction/tracking fields mismatch'
    assert imus,'0x02 IMU feedback topic missing'
    frames=[]; deadline=time.monotonic()+.35
    while time.monotonic()<deadline:
        if select.select([master],[],[],.01)[0]: frames.extend(parser.feed(os.read(master,4096)))
        rclpy.spin_once(node,timeout_sec=.01)
    assert frames and struct.unpack('<3f',frames[-1][2][:12])==(0,0,0),'stale cmd not zeroed'
    assert struct.unpack('<9f',frames[-1][2][:36])==(0,0,0,0,0,0,0,0,0)
    assert frames[-1][2][36:]==bytes(3),'stale auto-aim command not cleared'
    os.killpg(proc.pid,signal.SIGINT); output=proc.communicate(timeout=5)[0].decode()
    assert proc.returncode==0,output
    print('PASS ROS2 + PTY: merged 0x01 command, original 0x02 IMU feedback, timeout, clean shutdown')
finally:
    if proc and proc.poll() is None:
        os.killpg(proc.pid,signal.SIGKILL); proc.wait()
    node.destroy_node(); rclpy.shutdown(); os.close(master); os.close(slave)
