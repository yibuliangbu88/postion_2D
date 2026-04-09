# 平面定位系统（STM32F407）

本仓库用于基于 STM32F407 的平面定位系统开发，主工程为 `type_04_407VE_freeRTOS`。
当前方案使用正交磁编码器、IMU 和 ToF 离地测距实现平面定位，并通过 USB/UART/CAN 提供配置、调试和数据输出。

## 工程目录

- `type_04_407VE_freeRTOS`：主工程，基于 CubeMX + Keil + FreeRTOS/CMSIS-OS
- `type_04_407VE_freeRTOS/APP`：应用层任务，包括 IMU、编码器、ToF、融合、消息协议
- `type_04_407VE_freeRTOS/BSP`：板级驱动，包括 AS5048、DM_IMU、TOF050C、CAN、Flash
- `type_04_407VE_freeRTOS/Core`：启动、时钟、中断、FreeRTOS 任务创建
- `type_04_407VE_freeRTOS/MDK-ARM`：Keil 工程文件
- `docs`：论文、开题、中期等文档

## 当前硬件配置

- 主控：`STM32F407VE`
- 磁编码器：`AS5047P / AS5048`
- IMU：`DM_IMU`，通过 `CAN1` 通信
- ToF：`TOF050C`，通过 `I2C` 通信
- 调试/通信：`USB CDC`、`USART1`、`CAN`

默认编码器轮径：`70 mm`
默认最大离地高度：`150 mm`

## 坐标系约定

当前工程统一采用如下机体系定义：

- `SPI1` 对应 `X` 方向
- 面向磁编码器芯片看，`SPI1` 测量轮逆时针转动为 `X` 正方向
- `SPI2` 对应 `Y` 方向
- 面向磁编码器芯片看，`SPI2` 测量轮顺时针转动为 `Y` 正方向
- `IMU` 装配时与编码器机体系重合，代码中不再额外做 `X/Y` 翻转

也就是说，软件默认：

- 编码器机体系 = IMU 机体系
- 编码器先在机体系下输出 `Δx_body / Δy_body`
- 再使用 `IMU yaw` 将机体系位移旋转到世界系，得到 `X_world / Y_world`

## 核心算法约定

当前实现按以下思路组织：

- 编码器负责提供机体系平面位移增量
- IMU 的 `yaw` 负责把机体系位移旋转到世界坐标系
- IMU 加速度计主要用于打滑检测，不再直接参与常规融合位置积分
- 当编码器显示在动、但 IMU 平面加速度接近静止时，判定为疑似打滑
- 打滑时降低编码器可信度，并切换到 IMU 主导的短时位移估计
- ToF 用于检测离地高度；当 `h > 150 mm` 时，认为里程计腾空，编码器和 IMU 位移更新同时冻结

## ToF 高度补偿

当测量轮沿有坡度的地面运动时，编码器读到的是轮面路径长度 `ds`，但真正平面位移应为投影长度 `ds_xy`。
当前采用如下补偿关系：

```text
if ds <= |dh|:
    ds_xy = 0
else:
    ds_xy = sqrt(ds^2 - dh^2)

k = ds_xy / ds = sqrt(1 - (dh/ds)^2)
Δx_comp = k * Δx
Δy_comp = k * Δy
```

其中：

- `ds = sqrt(Δx_body^2 + Δy_body^2)`
- `dh` 为相邻周期 ToF 高度变化量
- `k` 为地形补偿比例系数，范围 `0~1`

## 软件任务结构

`type_04_407VE_freeRTOS/Core/Src/freertos.c` 中创建了以下主要任务：

- `defaultTask`：USB 设备栈初始化与保活
- `imu_Task`：IMU 数据请求、解析、姿态与加速度状态更新
- `encode_Task`：双磁编码器读取、正交里程计计算
- `lidar_Task`：ToF 距离采集与滤波
- `fusion_Task`：结合编码器、IMU、ToF 输出位置与状态
- `message_Task`：解析命令、管理配置、周期发送数据

## 当前上报格式

### USB / UART 周期上报

USB 和 UART 的周期数据已经切换为 `VOFA+ JustFloat` 格式。
当前发送共 8 个 `float`，顺序固定为：

1. `x_mm`
2. `y_mm`
3. `yaw_rad`
4. `h_mm`
5. `status`
6. `ax`
7. `ay`
8. `az`

说明：

- `status=0.0`：正常更新
- `status=1.0`：ToF 判定离地高度超过阈值，位置冻结
- 上电后延时 `1 s` 才开始周期发送
- `ax/ay/az` 为 IMU 当前原始加速度，单位 `m/s^2`

### CAN 周期上报

CAN 仍保持原有 8 字节紧凑格式：

- `x_cm`：2 字节，有符号，小端
- `y_cm`：2 字节，有符号，小端
- `yaw_cdeg`：2 字节，有符号，小端
- `slip_flag`：1 字节
- `motion_state`：1 字节

## 当前支持的核心配置命令

文本命令可通过 USB/UART 直接发送：

- `STATUS?`
- `COMM=ON`
- `COMM=OFF`
- `MODE=UART`
- `MODE=CAN`
- `SEND_TIME=<ms>`
- `ENC_D_MM=<mm>` 或 `WHEEL_D_MM=<mm>`
- `H_MAX_MM=<mm>` 或 `TOF_MAX_H_MM=<mm>`
- `IMU_TEMP_EN=<0|1>`
- `IMU_TEMP_SET=<cdeg>`
- `IMU_REBOOT`
- `IMU_SAVE`
- `MCU_REBOOT`

其中：

- `ENC_D_MM`：修改编码器轮径，写入 Flash，下次上电自动恢复
- `H_MAX_MM`：修改最大允许离地高度，写入 Flash，下次上电自动恢复
- 当 `ToF` 检测高度大于 `H_MAX_MM` 时，融合位置停止更新；高度恢复后继续更新
- `status` 通道会同步反映冻结状态

## 状态查询

发送 `STATUS?` 后，文本返回中会包含当前关键配置，例如：

```text
STATUS COMM=1 MODE_RUN=2 MODE_BOOT=2 SEND_CUR=100 SEND_BOOT=100 IMU_TEMP_EN=0 IMU_TEMP_CDEG=3500 UART1_TX=0 POSE_TEST=0 REC_TX=1 ENC_D_MM=70.0 H_MAX_MM=150 VER=V1.0.0
```

## 编译与烧录

Keil 工程文件：

- `type_04_407VE_freeRTOS/MDK-ARM/type_04_407VE.uvprojx`

## 文档说明

更详细的协议、任务实现说明见：

- `type_04_407VE_freeRTOS/APP/README.MD`

## 编码说明

当前仓库按以下原则维护编码：

- `APP`、`BSP` 源码统一为 `GBK/ANSI`
- 根目录文档如 `README.md` 保持文档友好的编码
- 这样可以兼顾 `ARMCC5/armasm` 编译稳定性与文档可读性