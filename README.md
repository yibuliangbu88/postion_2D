# 场地定位系统（STM32F407）

本仓库用于多传感器融合平面定位开发，主工程为 `type_04_407VE_freeRTOS`。  
当前方案基于 STM32F407，融合 IMU、双磁编码器、ToF，输出机体绝对位姿（X/Y/航向角）。

## 1. 目录说明

- `type_04_407VE_freeRTOS`：主工程（CubeMX + Keil + FreeRTOS/CMSIS-OS）
- `type_04_407VE_freeRTOS/APP`：应用层任务（IMU/编码器/LiDAR/融合/通信）
- `type_04_407VE_freeRTOS/BSP`：板级驱动（AS5048、dm_imu、TOF050C、CAN、Flash）
- `type_04_407VE_freeRTOS/Core`：启动、时钟、中断、FreeRTOS任务创建
- `type_04_407VE_freeRTOS/MDK-ARM`：Keil 工程
- `基于惯性传感器与正交里程计的平面定位系统设计与实现_王厚伟 (1).pdf`：算法参考文档

## 2. 硬件与接口

- 主控：STM32F407VE
- 编码器：AS5047P（协议兼容 AS5048）
- IMU：DM_IMU（CAN）
- 测距：TOF050C（I2C）
- 通信接口：CAN、UART、USB CDC
- 轮径：70 mm
- 编码器分辨率：16384 count/rev

说明：  
单 count 对应轮周位移建议按 `pi * 70 / 16384`（mm/count）计算，而不是 `70 / 16384`。

## 3. 软件任务架构（主工程）

在 `type_04_407VE_freeRTOS/Core/Src/freertos.c` 中创建任务：

- `imu_Task`：500 Hz，IMU数据读取与状态判断
- `encode_Task`：500 Hz，双编码器里程计
- `lidar_Task`：500 Hz，离地高度测量
- `fusion_Task`：500 Hz，融合位姿计算
- `message_Task`：命令解析、配置管理、数据发送

详细通信协议与命令表见：  
`type_04_407VE_freeRTOS/APP/README.MD`

## 4. 编译与烧录（Keil）

工程文件：

- `type_04_407VE_freeRTOS/MDK-ARM/type_04_407VE.uvprojx`

关键设置（已验证）：

1. `Target` 页：
- `IROM1 Start=0x08000000 Size=0x00080000`
- `IRAM1 Start=0x20000000 Size=0x0001C000`
- `IRAM2 Start=0x2001C000 Size=0x00004000`

2. `Debug -> Settings`：
- 接口 `SWD`
- `Connect: under Reset`
- 建议时钟 `1~4 MHz`
- 勾选 `Download to Flash`

3. `Flash Download` 页：
- 勾选 `Program`、`Verify`、`Reset and Run`
- 首次或异常恢复时执行 `Erase Full Chip`

说明：  
若未勾选 `Download to Flash`，可能出现程序未正确写入 Flash，表现为上电后 PC 落在 `0x20000000` 死循环。

## 5. 无 IMU/无编码器时的最小自检

即使没有外设，也可验证“程序主流程是否正常运行”：

1. 看任务句柄是否创建成功（Watch）：
- `IMUTaskHandle`
- `Mesage_TaskHandle`
- `ENCODETaskHandle`
- `LIDARTaskHandle`
- `FUSIONTaskHandle`

2. 看消息模块状态（Watch）：
- `g_req_queue`（应非空）
- `g_send_time_ms`
- `g_tx_enable`
- `g_active_mode`

3. 看融合心跳变量（Watch）：
- `g_fusion_state.update_tick`（应持续变化）
- `g_fusion_state.pos_world_x_mm`
- `g_fusion_state.pos_world_y_mm`

4. 通信链路检查：
- USB/UART 发送 `STATUS?`，应收到 `STATUS ...` + `ACK ...`

## 6. 当前进度与待办

已完成：

- 多任务框架搭建（500 Hz 主循环）
- IMU/编码器/ToF 融合流程联通
- 通信命令解析（CAN/UART/USB）
- 参数掉电保存（模式、发送周期、通信开关、IMU温控）

待优化：

- 无传感器场景下的模拟数据注入接口
- 异常诊断（HardFault寄存器快照）
- 联调脚本自动化回归

## 7. 串口1（USART1）通信命令速查（可直接复制）

当前通信串口固定为 `USART1`（PA9/PA10）：

- 波特率：`115200`
- 数据位：`8`
- 校验：`None`
- 停止位：`1`
- 流控：`None`

等效配置：`115200 8N1`

### 7.1 文本命令（推荐，发送时请带 `\r\n`）

可直接复制到串口助手（ASCII发送）：

```text
STATUS?
GET=STATUS
COMM=ON
COMM=OFF
MODE=UART
MODE=CAN
SEND_TIME=100
SEND_TIME=50
IMU_TEMP_EN=1
IMU_TEMP_EN=0
IMU_TEMP_SET=3500
IMU_CALI=ACC
IMU_CALI=GYRO
IMU_REBOOT
IMU_SAVE
UART1_TX=ON
UART1_TX=OFF
POSE_TEST=ON
POSE_TEST=OFF
MCU_REBOOT
SYS_REBOOT
```

说明：

- `MODE=UART/MODE=CAN`、`SEND_TIME=<ms>`：下次上电生效。
- 其余开关类命令一般立即生效（并按当前实现写入Flash保持）。

### 7.2 HEX命令（8字节，HEX发送）

帧格式固定为：

```text
0F A5 CMD D3 D4 D5 D6 AA
```

可直接复制的常用HEX命令：

```text
# 1) 开关周期发送（CMD=0x01）
0F A5 01 01 00 00 00 AA    # COMM=ON
0F A5 01 00 00 00 00 AA    # COMM=OFF

# 2) 修改通信模式（CMD=0x02，1=UART，2=CAN，下次上电生效）
0F A5 02 01 00 00 00 AA    # MODE=UART
0F A5 02 02 00 00 00 AA    # MODE=CAN

# 3) 修改发送周期SEND_TIME（CMD=0x03，小端）
0F A5 03 64 00 00 00 AA    # 100 ms
0F A5 03 32 00 00 00 AA    # 50 ms
0F A5 03 E8 03 00 00 AA    # 1000 ms

# 4) IMU温控（CMD=0x04）
0F A5 04 01 AC 0D 00 AA    # 使能=1，目标=3500 cdeg(35.00°C)
0F A5 04 00 AC 0D 00 AA    # 使能=0，目标=3500 cdeg

# 5) 读状态（CMD=0x05）
0F A5 05 00 00 00 00 AA

# 6) IMU校准（CMD=0x06）
0F A5 06 01 00 00 00 AA    # ACC
0F A5 06 02 00 00 00 AA    # GYRO

# 7) IMU重启（CMD=0x07）
0F A5 07 00 00 00 00 AA

# 8) IMU保存参数（CMD=0x08）
0F A5 08 00 00 00 00 AA

# 9) MCU重启（CMD=0x09）
0F A5 09 00 00 00 00 AA

# 10) UART1强制附加发送开关（CMD=0x0A）
0F A5 0A 01 00 00 00 AA    # ON
0F A5 0A 00 00 00 00 AA    # OFF

# 11) 姿态自增测试开关（CMD=0x0B）
0F A5 0B 01 00 00 00 AA    # POSE_TEST ON
0F A5 0B 00 00 00 00 AA    # POSE_TEST OFF
```

### 7.3 回包格式（便于判定命令是否成功）

文本回包：

```text
ACK CMD=<cmd> ST=<status> ARG=<arg0> VAL=<value>
```

状态码：

- `ST=0` 成功
- `ST=1` 参数错误
- `ST=2` 不支持
- `ST=3` 执行失败

状态查询会额外返回：

```text
STATUS COMM=<0|1> MODE_RUN=<n> MODE_BOOT=<n> SEND_CUR=<ms> SEND_BOOT=<ms> IMU_TEMP_EN=<0|1> IMU_TEMP_CDEG=<v> UART1_TX=<0|1> POSE_TEST=<0|1> VER=<version>
```

### 7.4 自动上报数据格式（当前版本）

UART/USB 文本上报（已改为 `mm/rad`）：

```text
X_MM=<x>,Y_MM=<y>,YAW_RAD=<sign><int>.<frac3>,SLIP=<0|1>,STATE=<n>
```

示例：

```text
X_MM=125,Y_MM=-38,YAW_RAD=+1.570,SLIP=0,STATE=1
```

### 7.5 串口1联调最短流程

1. 发送 `STATUS?`，确认收到 `STATUS...` 和 `ACK ... ST=0`。
2. 发送 `COMM=OFF`，确认自动上报停止。
3. 发送 `COMM=ON`，确认自动上报恢复。
4. 发送 `SEND_TIME=50`，再发送 `MCU_REBOOT`，重启后用 `STATUS?` 检查 `SEND_BOOT=50`。
5. 发送 `MODE=UART`，再次上电确认 `MODE_BOOT=1`（UART）。

完整协议与脚本参考：

- `type_04_407VE_freeRTOS/APP/README.MD`
- `type_04_407VE_freeRTOS/APP/tools/test_usb_uart.py`
- `type_04_407VE_freeRTOS/APP/tools/test_can.py`
