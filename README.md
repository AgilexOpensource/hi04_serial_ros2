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
