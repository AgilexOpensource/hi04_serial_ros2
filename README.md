# HiPNUC(hi04) serial ros2 package

## 原始工程

This repository is extracted from

`examples/ROS2/hipnuc_ws/src/`

Original repository:

<https://github.com/hipnuc/products.git>

commit: [5a43802](https://github.com/hipnuc/products/commit/5a4380272cd70402e7f8928b05a6af4bfa659807)

## 依赖安装

需要gps-msgs包，本文在humble下编译通过

```bash
sudo apt install ros-$ROS_DISTRO-gps-msgs
```

## USB规则

`src/hi04_serial_ros2/hipnuc_imu/config/head_imu.rules`路径下有将串口模块绑定在指定usbpath上的规则，另起了别名

## 启动读取

默认读取串口名为`/dev/head_imu`

```bash
ros2 launch hipnuc_imu run_imu.launch.py
```

## 问题解决

编译会出现：

```bash
--- stderr: hipnuc_imu_can                                                                        
/home/agilex/hi04_serial_ws/src/hi04_serial_ros2/hipnuc_imu_can/src/imu_node_can.cpp: In member function ‘void hipnuc_driver::CanImuPublisher::read_loop()’:
/home/agilex/hi04_serial_ws/src/hi04_serial_ros2/hipnuc_imu_can/src/imu_node_can.cpp:325:35: warning: comparison of integer expressions of different signedness: ‘canid_t’ {aka ‘unsigned int’} and ‘int’ [-Wsign-compare]
  325 |         if ((frame.can_id & 0x7f) != node_id)
      |             ~~~~~~~~~~~~~~~~~~~~~~^~~~~~~~~~
---
Finished <<< hipnuc_imu_can [6.82s]
Finished <<< hipnuc_imu [7.21s]                                                                
--- stderr: hipnuc_gnss                              
/home/agilex/hi04_serial_ws/src/hi04_serial_ros2/hipnuc_gnss/src/ins_module.cpp:35:21: warning: ‘raw’ defined but not used [-Wunused-variable]
   35 | static hipnuc_raw_t raw;
      |                     ^~~
---
Finished <<< hipnuc_gnss [8.11s]
```

只是warn，可以忽略

### 串口 IMU 的 TF 发布

`hipnuc_imu` 支持以下启动参数，也可以在 `hipnuc_config.yaml` 的
`IMU_publisher.ros__parameters` 中设置：

```yaml
publish_tf: false
tf_parent_frame: "world"
tf_child_frame_id: ""  # 未设置或为空时使用 frame_id
```

启用示例：

```bash
ros2 launch hipnuc_imu run_imu.launch.py publish_tf:=true tf_parent_frame:=world
```

启用后在 `/tf` 发布 `tf_parent_frame -> tf_child_frame_id`。`tf_child_frame_id`
必须为字符串，未设置或为空时沿用 `frame_id`；有效名称不能为空、以 `/` 开头或包含空白字符，
启用 TF 时不能与父坐标系相同。此参数只影响 TF，不改变 IMU 消息的 `frame_id`。
例如 `frame_id:=imu_head_link tf_child_frame_id:=imu_head` 可分别设置消息和 TF 坐标系。
旋转取自 IMU 四元数（归一化后广播），平移为零，时间戳与 IMU
消息一致；即使 `imu_switch` 关闭，TF 仍可独立发布。无效四元数不发布 TF。
这些参数与现有参数一样在节点启动时读取，修改后需重启。

`tf_parent_frame` 应对应设备姿态的实际参考坐标系；修改名称不会转换姿态数据。
此功能不提供位置估计，也不代表 `base_link` 到 IMU 的固定安装变换。
若其他节点已发布同一子坐标系的 TF，请避免重复发布。

动态 TF 使用标准 `/tf`，静态安装变换使用 `/tf_static`。通常不需要改话题名；
需要隔离 TF 时，可以用 ROS remapping，并同步配置 TF 接收端。例如直接运行节点：

```bash
ros2 run hipnuc_imu talker --ros-args -p publish_tf:=true -p tf_parent_frame:=world -p frame_id:=imu_head_link -r /tf:=/imu_tf
```

### 串口断线检测与重连（hipnuc_imu）

驱动始终打开配置中的 `serial_port`，每次重连重新解析该路径。推荐用 udev rules
提供固定名称（例如 `/dev/head_imu`）。如果配置的是 `/dev/ttyUSB0`，
拔插后变成 `/dev/ttyUSB1`，驱动会对原路径报错并重试，不自动搜索其他设备。
路径被其他设备复用时不能仅凭路径识别物理设备，因此固定名称更可靠。

参数可通过 `run_imu.launch.py` 或 YAML 配置：

- `wait_for_device_timeout`：首次启动等待有效 IMU 数据的总时限，单位秒，
  默认 `-1.0` 无限等待；`0.0` 立即超时退出，正数到期报错退出。
  首次等待独立于断线后的重试次数。
- `reconnect_timeout`：每次尝试前的等待时间，单位秒，默认 `6.0`，必须大于零。
  断线后的第一次重试也等待此间隔；首次启动立即尝试打开。
- `reconnect_attempts`：每次断线后的重试上限，默认 `-1` 无限重试；
  `0` 断线即退出，不尝试重新打开；`3` 最多重新打开三次，
  全部失败后报错并以状态码 1 退出。收到有效 IMU 帧后清零，下次断线重新计数。
- `data_timeout`：连续收不到有效 IMU 帧的超时，单位秒，默认 `2.0`，
  必须大于零，应大于设备正常输出间隔。无数据或持续无效数据均触发报错和断线处理。

串口挂断、读错误和流结束会立即触发断线处理；静默停止输出由 `data_timeout`
检测。仅打开串口不算连接成功，必须收到有效的 0x83 或 0x91 IMU 帧。
重连打开后无有效数据也算该次失败，不会清零重试次数。
超时使用单调时钟，不受 ROS 仿真时间影响。Ctrl-C 可中断等待。

示例：

```bash
ros2 launch hipnuc_imu run_imu.launch.py serial_port:=/dev/head_imu \
  wait_for_device_timeout:=30.0 reconnect_timeout:=1.0 reconnect_attempts:=3 data_timeout:=2.0
```
