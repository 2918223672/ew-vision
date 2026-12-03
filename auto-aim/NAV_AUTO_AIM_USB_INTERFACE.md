# 导航与自瞄到 C 板的 ROS/USB 接口

## 结论

本接口使用本仓库的 `navigation/ros2/sentry_cboard_bridge` 作为 C 板 USB 的唯一所有者。导航速度和自瞄 ROS2 话题由该节点合并成 `0x01` 命令帧发给电控。

自瞄的 `standard` 程序现在只走 ROS2 话题，不直接打开串口。唯一的 C 板 USB 所有者是 `sentry_cboard_bridge`：桥接接收导航和自瞄话题，合并成 `0x01` 命令帧发给 C 板，并把 `0x02` IMU 回传为 `serial/imu`。旧串口实现仍可用于单独的通信诊断工具，不再作为自瞄运行入口。

## 话题映射

| 来源/用途 | 话题 | ROS 类型 | 使用字段 | C 板帧用途 |
| --- | --- | --- | --- | --- |
| 导航输出 | `cmd_vel` | `geometry_msgs/msg/Twist` | `linear.x`, `linear.y`, `angular.z` | `vx`, `vy`, `wz`，底盘速度前缀 |
| C 板姿态输入 | `serial/imu` | `sensor_msgs/msg/Imu` | `orientation.x/y/z/w` | 自瞄解算输入，不是本帧命令字段 |
| 自瞄云台 | `cmd_gimbal_joint` | `sensor_msgs/msg/JointState` | `gimbal_pitch_joint`, `gimbal_yaw_joint` 的 `position` | `gimbal.pitch`, `gimbal.yaw`，弧度 |
| 自瞄射击 | `cmd_shoot` | `example_interfaces/msg/UInt8` | `data`，0/1 | `shoot.fire` |
| 自瞄跟踪状态 | `tracker/target` | `auto_aim_interfaces/msg/Target` | `tracking` | `tracking` 布尔值 |

Nav2 最终速度通过配置的 `cmd_vel_topic` 输入桥接节点，默认 `/cmd_vel`。节点在导航话题超时 100 ms 后将速度归零。

自瞄的 `io::Command` 映射为：

```text
command.pitch   -> cmd_gimbal_joint.position[name == "gimbal_pitch_joint"]
command.yaw     -> cmd_gimbal_joint.position[name == "gimbal_yaw_joint"]
command.shoot   -> cmd_shoot.data (0/1)
command.control -> tracker/target.tracking
```

没有有效瞄准解时，程序发布零角度、`shoot=0`、`tracking=false`。当前配置 `auto_fire: false`，所以算法不会请求开火。

## USB 帧布局

以下字段顺序和大小来自本地 ROS2 驱动 `SendRobotCmdData`。帧总长 49 字节，`len = sizeof(SendRobotCmdData) - 6 = 43`。多字节浮点和时间戳使用该驱动的本机打包布局；CRC8/CRC16 由驱动添加。

| 字节偏移 | 长度 | 字段 | 提供方 |
| ---: | ---: | --- | --- |
| 0 | 1 | SOF，固定 `0x5A` | ROS2 C 板驱动 |
| 1 | 1 | 数据长度，43 | ROS2 C 板驱动 |
| 2 | 1 | 命令 ID，`0x01` | ROS2 C 板驱动 |
| 3 | 1 | 帧头 CRC8 | ROS2 C 板驱动 |
| 4-7 | 4 | `time_stamp`，uint32 | ROS2 C 板驱动 |
| 8-11 | 4 | `speed_vector.vx`，float32 | 导航 `cmd_vel.linear.x` |
| 12-15 | 4 | `speed_vector.vy`，float32 | 导航 `cmd_vel.linear.y` |
| 16-19 | 4 | `speed_vector.wz`，float32 | 导航 `cmd_vel.angular.z` |
| 20-23 | 4 | `chassis.roll`，float32 | 现有驱动结构字段 |
| 24-27 | 4 | `chassis.pitch`，float32 | 现有驱动结构字段 |
| 28-31 | 4 | `chassis.yaw`，float32 | 现有驱动结构字段 |
| 32-35 | 4 | `chassis.leg_lenth`，float32 | 现有驱动结构字段 |
| 36-39 | 4 | `gimbal.pitch`，float32 | 自瞄 `cmd_gimbal_joint` |
| 40-43 | 4 | `gimbal.yaw`，float32 | 自瞄 `cmd_gimbal_joint` |
| 44 | 1 | `shoot.fire` | 自瞄 `cmd_shoot` |
| 45 | 1 | `shoot.fric_on` | 桥接固定为 0 |
| 46 | 1 | `tracking.tracking` | 自瞄 `tracker/target` |
| 47-48 | 2 | 整帧 CRC16 | ROS2 C 板驱动 |

所以命令段的实际顺序为：

```text
导航速度 vx, vy, wz
现有 chassis 字段 roll, pitch, yaw, leg_lenth
自瞄云台 pitch, yaw
自瞄射击 fire, fric_on
自瞄跟踪 tracking
```

## 本次代码改动

- `auto-aim/io/ros_cboard.hpp`、`auto-aim/io/ros_cboard.cpp`：新增 ROS2 适配器。订阅 `serial/imu`，验证并插值四元数；发布 `cmd_gimbal_joint`、`cmd_shoot`、`tracker/target`。
- `auto-aim/src/standard.cpp`：`standard` 只使用 `io::RosCBoard`，不再有直接串口分支。
- `auto-aim/CMakeLists.txt`：只有启用 `BUILD_ROS2_AUTO_AIM` 才构建 ROS2/USB 版 `standard`。
- `navigation/ros2/sentry_cboard_bridge`：合并导航和自瞄字段；使用正式 `0x01` 下行命令与原有 `0x02` IMU 上行，不新增测试专用帧。

关键发布逻辑：

```cpp
gimbal.name = {"gimbal_pitch_joint", "gimbal_yaw_joint"};
gimbal.position = {command.pitch, command.yaw};
gimbal_pub_->publish(gimbal);

shoot.data = command.control && command.shoot ? 1 : 0;
shoot_pub_->publish(shoot);

target.tracking = command.control;
target_pub_->publish(target);
```

## 构建与启动

需要先加载 ROS2 Humble 和本地 `auto_aim_interfaces` overlay，并构建 USB 桥接包：

```bash
source /opt/ros/humble/setup.bash
source /home/ew/ros_ws/install/setup.bash
cd /home/ew/Desktop/ew-vision/ew-vision
colcon --log-base navigation/log build \
  --base-paths navigation/ros2/sentry_cboard_bridge \
  --build-base navigation/build --install-base navigation/install \
  --symlink-install --packages-select sentry_cboard_bridge
source navigation/install/setup.bash
cmake -S /home/ew/Desktop/ew-vision/ew-vision \
  -B /home/ew/Desktop/ew-vision/ew-vision/build_ros2 \
  -DBUILD_ROS2_AUTO_AIM=ON \
  -DOpenVINO_DIR=/opt/intel/openvino_2024.6.0/runtime/cmake
cmake --build /home/ew/Desktop/ew-vision/ew-vision/build_ros2 \
  --target standard -j2
```

在终端一启动唯一 USB 桥接；设备路径按本机 `by-id` 查询结果填写：

```bash
cd /home/ew/Desktop/ew-vision/ew-vision/auto-aim
ros2 run sentry_cboard_bridge bridge --ros-args -p device:=/dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_305F35873034-if00
```

在终端二启动自瞄：

```bash
source /opt/ros/humble/setup.bash
source /home/ew/ros_ws/install/setup.bash
source /home/ew/Desktop/ew-vision/ew-vision/navigation/install/setup.bash
cd /home/ew/Desktop/ew-vision/ew-vision/auto-aim
../build_ros2/auto-aim/standard configs/sentry_step1.yaml
```

## 联调前待确认

1. 本地 USB 桥接把 `fric_on` 固定为 0；当前自瞄配置 `auto_fire: false`，测试期间不开火。
2. 导航命令超时和自瞄话题超时都会清零对应字段；USB 桥接失连后停止发布 IMU。
3. 实机验收脚本只发布零速度、零角度、不跟踪、不射击；它验证正常 `0x01` USB 发送和持续 `0x02` IMU 接收。电控是否解析命令通过调试器检查现有接收结构，不增加协议回显。
