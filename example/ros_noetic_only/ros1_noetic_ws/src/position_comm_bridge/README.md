# ROS1 Noetic USB Bridge (独立目录)

路径：`example/ros_noetic_only/ros1_noetic_ws`

## 编译

```bash
cd ~/keil/example/postion/example/ros_noetic_only/ros1_noetic_ws
catkin_make
source devel/setup.bash
```

## 运行

```bash

roslaunch position_comm_bridge position_comm_bridge.launch pose_pub_hz:=50.0

roslaunch position_comm_bridge position_comm_bridge.launch \
  pose_pub_hz:=50.0 \
  usb_vid:=0x0483 usb_pid:=0x5740 usb_interface:=0 usb_ep_in:=0x81 usb_ep_out:=0x01
  
```

## Topic

发送：

- `/tx_hex` (`std_msgs/String`)
- `/tx_raw` (`std_msgs/UInt8MultiArray`)

接收：

- `/rx_hex` (`std_msgs/String`)
- `/rx_raw` (`std_msgs/UInt8MultiArray`)

位姿输出：

- `/pose_vel` (`geometry_msgs/Pose2D`)
  - `x`: 单位 `m`
  - `y`: 单位 `m`
  - `theta`: 单位 `rad`
  - 发布频率默认 `50Hz`

节点从 USB 文本帧中解析：

```text
X_MM=123,Y_MM=-45,YAW_RAD=+1.570,SLIP=0,STATE=1
```

并自动换算为 `m/rad` 后发布到 `/pose_vel`。

示例发送命令：

```bash
rostopic pub -1 /tx_hex std_msgs/String "data: '0F A5 05 00 00 00 00 AA'"
```
