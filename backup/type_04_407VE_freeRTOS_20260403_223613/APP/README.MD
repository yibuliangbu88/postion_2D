# APP 层任务与协议说明

本文档描述 `type_04_407VE_freeRTOS/APP` 下的应用层任务、坐标约定、通信协议和当前对外行为。

---

## 1. 任务结构

系统主要任务在 `Core/Src/freertos.c` 中创建：

| 任务 | 入口函数 | 周期 | 主要职责 |
|---|---|---:|---|
| `defaultTask` | `StartDefaultTask` | `osDelay(1)` | 初始化 USB 设备栈 |
| `IMU_Task` | `imu_Task` | `2 ms` | 请求并解析 DM_IMU 数据，输出姿态和加速度状态 |
| `ENCODE_Task` | `encode_Task` | `2 ms` | 读取双磁编码器，输出正交里程计 |
| `LIDAR_Task` | `lidar_Task` | `2 ms` | 读取 ToF 离地高度 |
| `FUSION_Task` | `fusion_Task` | `2 ms` | 融合编码器、IMU、ToF |
| `Mesage_Task` | `message_Task` | 主循环 `osDelay(1)` | 命令解析、状态查询、周期发送 |

默认优先级：

- `IMU_Task`、`FUSION_Task`：`osPriorityRealtime`
- `ENCODE_Task`、`LIDAR_Task`：`osPriorityHigh`
- `Mesage_Task`：`osPriorityNormal`

---

## 2. 坐标系约定

### 2.1 机体系定义

当前工程统一采用以下机体系：

- `SPI1 -> X`
- 面向磁编码器芯片看，`SPI1` 顺时针转动为 `X` 正方向
- `SPI2 -> Y`
- 面向磁编码器芯片看，`SPI2` 顺时针转动为 `Y` 负方向

对应配置位于：

- `APP/app_build_config.h`

当前符号宏为：

```c
#define APP_ENCODE_SENSOR1_SIGN   (+1.0f)
#define APP_ENCODE_SENSOR2_SIGN   (-1.0f)
#define APP_ENCODE_BODY_X_SIGN    (+1.0f)
#define APP_ENCODE_BODY_Y_SIGN    (+1.0f)
```

### 2.2 IMU 对齐规则

IMU 不再在软件里单独做 `X/Y` 方向翻转。当前默认前提是：

- IMU 装配时已经与编码器机体系对齐
- `IMU X/Y` 直接视为编码器同一机体系下的 `X/Y`

代码中已经按这个前提实现：

- IMU 机体系加速度直接参与打滑判断
- IMU 输出位置对外统一跟随编码器世界坐标，避免派生出第二套 `X/Y`

---

## 3. 各任务实现要点

### 3.1 IMU 任务 `IMU_app.c`

主要流程：

1. 上电稳定后，通过 `CAN1` 周期请求 IMU 数据
2. 驱动在 CAN 接收回调中解析欧拉角、加速度、陀螺仪、四元数
3. 任务层根据最近接收时间判断 IMU 是否有效
4. IMU `X/Y` 加速度按与编码器一致的机体系参与运动判定和打滑判定
5. 对外暴露姿态、机体系加速度、世界系加速度和融合速度

说明：

- IMU 坐标不做额外软件翻转
- `imuState.fused_pos_world_x_mm / y_mm` 直接使用编码器世界坐标

### 3.2 编码器任务 `encode_app.c`

主要流程：

1. 周期读取两路 AS5048 角度
2. 计算单周期增量和累计圈数
3. 换算为机体系 `X/Y` 位移
4. 结合 `yaw` 投影到世界系
5. 输出位置、速度、加速度与打滑辅助信息

默认参数：

- 轮径：`70 mm`
- 半径：`35 mm`
- 正交模型：启用

### 3.3 ToF 任务 `lidar_app.c`

主要流程：

1. 周期读取 ToF 离地距离
2. 对有效值进行滤波
3. 当离地高度大于阈值时，置位 `hold_update_active`
4. 高度恢复后清除冻结状态

说明：

- 当前 `H_MM` 直接由 ToF 有效测距换算
- `hold_update_active` 会被融合层读取，用于冻结位置更新

### 3.4 融合任务 `fusion_app.c`

主要流程：

1. 读取编码器、IMU、ToF 状态
2. 利用 ToF 做地形/离地状态约束
3. 利用 IMU 航向角将机体系位移旋转到世界系
4. 当 ToF 触发离地冻结时，停止位置继续积分
5. 输出统一的 `X/Y/Yaw/H/Slip/State`

---

## 4. 通信映射

默认映射：

- IMU CAN：`CAN1`
- 通信 CAN：`CAN2`
- 文本串口：`USART1`
- USB：`CDC` 虚拟串口

---

## 5. 文本命令

支持的常用文本命令：

- `STATUS?`
- `GET=STATUS`
- `COMM=ON`
- `COMM=OFF`
- `MODE=UART`
- `MODE=CAN`
- `SEND_TIME=<ms>`
- `ENC_D_MM=<mm>`
- `WHEEL_D_MM=<mm>`
- `H_MAX_MM=<mm>`
- `TOF_MAX_H_MM=<mm>`
- `IMU_TEMP_EN=<0|1>`
- `IMU_TEMP_SET=<cdeg>`
- `IMU_CALI=ACC`
- `IMU_CALI=GYRO`
- `IMU_REBOOT`
- `IMU_SAVE`
- `MCU_REBOOT`
- `SYS_REBOOT`
- `UART1_TX=ON`
- `UART1_TX=OFF`
- `UART1_TX=<0|1>`
- `POSE_TEST=ON`
- `POSE_TEST=OFF`
- `POSE_TEST=<0|1>`

补充说明：

- `ENC_D_MM` / `WHEEL_D_MM`：修改编码器轮径，写入 Flash
- `H_MAX_MM` / `TOF_MAX_H_MM`：修改最大离地高度阈值，写入 Flash
- `SEND_TIME=<ms>`：修改周期发送间隔，下次上电生效
- `MODE=UART/CAN`：修改下次上电默认通信模式

---

## 6. 二进制命令帧

统一格式：

```text
[0]=0x0F [1]=0xA5 [2]=CMD [3..6]=Payload [7]=0xAA
```

当前主要命令：

| CMD | 含义 | 说明 |
|---|---|---|
| `0x01` | `COMM_ENABLE` | 周期发送开关 |
| `0x02` | `MODE_SWITCH` | 下次上电 UART/CAN 模式 |
| `0x03` | `SEND_TIME` | 下次上电发送周期 |
| `0x04` | `IMU_TEMP_CTRL` | IMU 温控 |
| `0x05` | `GET_STATUS` | 查询状态 |
| `0x06` | `IMU_CALIB` | IMU 标定 |
| `0x07` | `IMU_REBOOT` | IMU 重启 |
| `0x08` | `IMU_SAVE_PARAM` | IMU 参数保存 |
| `0x09` | `MCU_REBOOT` | MCU 软复位 |
| `0x0A` | `UART1_FORCE_TX` | 串口1附加发送开关 |
| `0x0B` | `POSE_TEST` | 自增姿态测试开关 |
| `0x0F` | `ENC_WHEEL_DIAMETER` | 修改编码器轮径 |
| `0x10` | `TOF_MAX_HOLD_HEIGHT` | 修改最大离地高度阈值 |

---

## 7. ACK 与状态返回

### 7.1 文本 ACK

```text
ACK CMD=<cmd> ST=<status> ARG=<arg0> VAL=<value>
```

状态码：

- `ST=0`：成功
- `ST=1`：参数错误
- `ST=2`：不支持
- `ST=3`：执行失败

### 7.2 状态查询文本返回

当前状态返回格式：

```text
STATUS COMM=<0|1> MODE_RUN=<n> MODE_BOOT=<n> SEND_CUR=<ms> SEND_BOOT=<ms> IMU_TEMP_EN=<0|1> IMU_TEMP_CDEG=<v> UART1_TX=<0|1> POSE_TEST=<0|1> REC_TX=<0|1> ENC_D_MM=<mm> H_MAX_MM=<mm> VER=<version>
```

重点字段：

- `SEND_CUR`：当前运行发送周期
- `SEND_BOOT`：下次上电发送周期
- `ENC_D_MM`：当前轮径配置
- `H_MAX_MM`：当前离地冻结阈值
- `REC_TX`：运行时周期发送状态

---

## 8. 周期数据输出

### 8.1 USB / UART

当前 USB/UART 周期上报为 `VOFA+ JustFloat`，发送 5 个 `float`：

1. `x_mm`
2. `y_mm`
3. `yaw_rad`
4. `h_mm`
5. `status`

打包格式：

- 数据区：`5 * float = 20 byte`
- 帧尾：`00 00 80 7F`
- 总长度：`24 byte`

当前 `status` 定义：

- `0.0`：正常
- `1.0`：ToF 高度超阈值，融合位置冻结

上电后默认延时 `1 s` 才开始周期发送。

补充约定：

- `x_mm / y_mm` 对外统一使用编码器世界坐标
- `yaw_rad` 对外统一使用 IMU 航向角
- `status` 直接对应 `hold_update_active` 的显示语义，便于在 `VOFA+` 中观察冻结状态

### 8.2 CAN

CAN 仍保留历史 8 字节格式：

- `[0..1]`：`x_cm`
- `[2..3]`：`y_cm`
- `[4..5]`：`yaw_cdeg`
- `[6]`：`slip_flag`
- `[7]`：`motion_state`

---

## 9. 当前配置生效时机

| 参数 | 生效时机 |
|---|---|
| `COMM_ENABLE` | 立即生效，并保存 |
| `IMU_TEMP_EN / IMU_TEMP_SET` | 立即生效，并保存 |
| `ENC_D_MM / WHEEL_D_MM` | 立即生效，并保存到 Flash |
| `H_MAX_MM / TOF_MAX_H_MM` | 立即生效，并保存到 Flash |
| `SEND_TIME` | 下次上电生效 |
| `MODE=UART/CAN` | 下次上电生效 |
| `MCU_REBOOT` | ACK 后立即复位 |

---

## 10. 联调建议

### 10.1 上位机联调顺序

1. 发送 `STATUS?`，确认状态可返回
2. 发送 `COMM=ON`，确认周期发送开启
3. 在 VOFA+ 中按 `JustFloat` 配置 5 通道显示
4. 修改 `ENC_D_MM` 与 `H_MAX_MM`，再用 `STATUS?` 检查是否写入成功
5. 抬起设备让 ToF 高于阈值，确认 `status` 变为 `1.0`

### 10.2 VOFA+ 通道建议

- 通道1：`X_MM`
- 通道2：`Y_MM`
- 通道3：`YAW_RAD`
- 通道4：`H_MM`
- 通道5：`STATUS`

---

## 11. 文档更新说明

本次已补齐以下此前容易遗漏的内容：

- 坐标系约定：`SPI1 -> X`、`SPI2 -> Y`
- IMU 与编码器坐标已统一，不再额外翻转
- USB/UART 已切换为 `VOFA+ JustFloat`
- 新增 `ENC_D_MM` / `H_MAX_MM` 命令说明
- 新增 `0x0F` / `0x10` 二进制命令说明
- 新增上电延时 `1 s` 发送说明
- 新增 ToF 超高冻结位置更新说明

---

## 12. 编码说明

当前与本 APP 层配套的编码约定如下：

- 文档文件使用 `UTF-8`
- `APP`、`BSP` 以及 `Core/Src/main.c` 这类直接参与 `Keil/ARMCC5` 编译的源码文件使用 `GBK/ANSI`

这样做的目的，是在保留中文注释可读性的同时，避免 `ARMCC5/armasm` 因源码编码问题出现编译异常。
