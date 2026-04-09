# 多传感器融合任务开发说明（APP）

本文档面向后续联调与二次开发，描述 `type_04_407VE_freeRTOS/APP` 目录下各模块的职责、通信协议、VOFA+ 输出格式以及当前定位链路的工作方式。

---

## 1. 任务总体架构

系统在 `Core/Src/freertos.c` 中创建以下线程：

| 任务名 | 入口函数 | 周期 | 主要职责 |
|---|---|---:|---|
| `defaultTask` | `StartDefaultTask` | `osDelay(1)` | USB 设备栈初始化与保活 |
| `IMU_Task` | `imu_Task` | `2 ms` | 读取 DM_IMU，输出姿态、角度、加速度、打滑检测辅助量 |
| `ENCODE_Task` | `encode_Task` | `2 ms` | 读取双路 AS5048，计算机体系 X/Y 位移与速度 |
| `LIDAR_Task` | `lidar_Task` | `2 ms` | 读取 TOF 高度 |
| `FUSION_Task` | `fusion_Task` | `2 ms` | 汇总编码器、IMU、ToF，生成统一状态 |
| `Mesage_Task` | `message_Task` | 主循环 + `osDelay(1)` | 解析命令、处理配置、周期发送数据 |

当前优先级：

- `IMU_Task`、`FUSION_Task`：`osPriorityRealtime`
- `ENCODE_Task`：`osPriorityHigh`
- `LIDAR_Task`：`osPriorityHigh`
- `Mesage_Task`：`osPriorityNormal`

---

## 2. 坐标系与整体思路

### 2.1 编码器坐标系

当前约定：

- `SPI1 -> X`
- `SPI2 -> Y`
- 上电时，按当前机械安装方向将两路磁编码器映射到机体系 `X/Y`
- 正负方向由 `APP/app_build_config.h` 中的符号宏决定

相关宏：

```c
#define APP_ENCODE_SENSOR1_SIGN   (+1.0f)
#define APP_ENCODE_SENSOR2_SIGN   (-1.0f)
#define APP_ENCODE_BODY_X_SIGN    (+1.0f)
#define APP_ENCODE_BODY_Y_SIGN    (+1.0f)
```

如果机械极性变化，优先修改上述宏，不要在业务代码里反复硬编码取反。

### 2.2 IMU 与世界坐标

当前实现思路：

- IMU 安装坐标系与编码器机体系对齐
- 编码器负责主里程
- IMU 的 `yaw` 用于将机体系增量旋转到世界系
- IMU 加速度积分得到的速度仅用于打滑检测，不直接主导主里程输出

### 2.3 ToF 高度冻结

- 默认最大离地高度阈值：`150 mm`
- 当 `ToF > H_MAX_MM` 时，认为里程计腾空
- 腾空期间冻结位置更新
- 高度恢复到阈值以内后，继续更新

---

## 3. 各模块职责

### 3.1 `IMU_app.c`

主要职责：

1. 通过 `CAN1` 收取 DM_IMU 数据
2. 维护欧拉角、角速度、加速度等状态
3. 输出 `yaw_rad` 以及机体系加速度
4. 对加速度做滤波，并积分得到机体系速度估计，供打滑检测使用

输出重点：

- `yaw_deg`
- `yaw_rad`
- `body_accel_x_mps2`
- `body_accel_y_mps2`
- `body_accel_z_mps2`
- `imu_vel_body_x_mms`
- `imu_vel_body_y_mms`

### 3.2 `encode_app.c`

主要职责：

1. 读取两路 AS5048 绝对角度
2. 做回卷修正并累计总角度
3. 根据轮径换算位移
4. 生成机体系 `delta_body_x_mm / delta_body_y_mm`
5. 差分得到 `vel_body_x_mms / vel_body_y_mms`

当前默认几何参数：

- 轮径：`70 mm`
- 半径：`35 mm`
- 双编码器夹角：`90°`

### 3.3 `lidar_app.c`

主要职责：

1. 读取 ToF 原始高度
2. 输出 `raw_distance_mm` 与 `filtered_distance_mm`
3. 更新 `valid`、`sample_count`、`update_tick`
4. 为融合层提供离地高度判断依据

### 3.4 `fusion_app.c`

主要职责：

1. 读取编码器、IMU、ToF 三路状态
2. 以编码器为主里程来源
3. 用 IMU `yaw` 将机体系位移投影到世界系
4. 结合 IMU 速度估计做打滑检测
5. 在 ToF 高度超限时冻结位置更新
6. 汇总输出 `x/y/yaw/h/state`

当前原则：

- 编码器负责主里程
- IMU 积分速度只负责打滑检测
- ToF 超限时，编码器和 IMU 对位置的更新都被冻结

---

## 4. 通信映射

默认通道：

- IMU CAN：`CAN1`
- 通信 CAN：`CAN2`
- 通信 UART：`USART1`
- USB：`CDC`

---

## 5. 文本命令

支持的主要文本命令：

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
- `POS_CLEAR`
- `CLEAR_XY`
- `RESET_XY`

参数说明：

- `ENC_D_MM` / `WHEEL_D_MM`：修改编码器轮径，并写入 Flash
- `H_MAX_MM` / `TOF_MAX_H_MM`：修改最大离地高度，并写入 Flash
- `SEND_TIME=<ms>`：修改周期发送间隔
- `MODE=UART/CAN`：切换上电后的主通信模式
- `POS_CLEAR` / `CLEAR_XY` / `RESET_XY`：清零 X/Y 累计位移

---

## 6. 二进制命令

统一格式：

```text
[0]=0x0F [1]=0xA5 [2]=CMD [3..6]=Payload [7]=0xAA
```

命令表：

| CMD | 名称 | 说明 |
|---|---|---|
| `0x01` | `COMM_ENABLE` | 周期发送开关 |
| `0x02` | `MODE_SWITCH` | 切换 UART/CAN 上电模式 |
| `0x03` | `SEND_TIME` | 设置发送周期 |
| `0x04` | `IMU_TEMP_CTRL` | IMU 温控 |
| `0x05` | `GET_STATUS` | 查询状态 |
| `0x06` | `IMU_CALIB` | IMU 校准 |
| `0x07` | `IMU_REBOOT` | IMU 重启 |
| `0x08` | `IMU_SAVE_PARAM` | IMU 保存参数 |
| `0x09` | `MCU_REBOOT` | MCU 软复位 |
| `0x0A` | `UART1_FORCE_TX` | 串口1附加发送开关 |
| `0x0B` | `POSE_TEST` | 姿态测试开关 |
| `0x0C` | `RECORD_START` | 开始记录 |
| `0x0D` | `RECORD_STOP` | 停止记录 |
| `0x0E` | `POS_CLEAR` | 清零 X/Y 位移 |
| `0x0F` | `ENC_WHEEL_DIAMETER` | 设置编码器轮径 |
| `0x10` | `TOF_MAX_HOLD_HEIGHT` | 设置最大离地冻结高度 |

常用 HEX 示例：

- 开启周期发送：`0F A5 01 01 00 00 00 AA`
- 关闭周期发送：`0F A5 01 00 00 00 00 AA`
- 切换上电 UART：`0F A5 02 01 00 00 00 AA`
- 切换上电 CAN：`0F A5 02 02 00 00 00 AA`
- 设置发送周期 100 ms：`0F A5 03 64 00 00 00 AA`
- 设置 IMU 温控 35.00 C：`0F A5 04 01 AC 0D 00 AA`
- 查询状态：`0F A5 05 00 00 00 00 AA`
- 清零 X/Y 位移：`0F A5 0E 00 00 00 00 AA`
- 设置编码器轮径 70 mm：`0F A5 0F 46 00 00 00 AA`
- 设置最大离地高度 150 mm：`0F A5 10 96 00 00 00 AA`

### 6.1 文本命令对应 ASCII HEX

如果上位机或单片机不方便直接发送文本，可以把 ASCII 文本按十六进制发送，并在结尾加 `0D 0A`：

- `STATUS?\r\n` -> `53 54 41 54 55 53 3F 0D 0A`
- `POS_CLEAR\r\n` -> `50 4F 53 5F 43 4C 45 41 52 0D 0A`
- `CLEAR_XY\r\n` -> `43 4C 45 41 52 5F 58 59 0D 0A`
- `RESET_XY\r\n` -> `52 45 53 45 54 5F 58 59 0D 0A`
- `COMM=ON\r\n` -> `43 4F 4D 4D 3D 4F 4E 0D 0A`
- `COMM=OFF\r\n` -> `43 4F 4D 4D 3D 4F 46 46 0D 0A`
- `MODE=UART\r\n` -> `4D 4F 44 45 3D 55 41 52 54 0D 0A`
- `MODE=CAN\r\n` -> `4D 4F 44 45 3D 43 41 4E 0D 0A`
- `SEND_TIME=100\r\n` -> `53 45 4E 44 5F 54 49 4D 45 3D 31 30 30 0D 0A`
- `ENC_D_MM=70\r\n` -> `45 4E 43 5F 44 5F 4D 4D 3D 37 30 0D 0A`
- `H_MAX_MM=150\r\n` -> `48 5F 4D 41 58 5F 4D 4D 3D 31 35 30 0D 0A`
- `UART1_TX=ON\r\n` -> `55 41 52 54 31 5F 54 58 3D 4F 4E 0D 0A`
- `POSE_TEST=ON\r\n` -> `50 4F 53 45 5F 54 45 53 54 3D 4F 4E 0D 0A`

---

## 7. ACK 与状态查询

文本 ACK 格式：

```text
ACK CMD=<cmd> ST=<status> ARG=<arg0> VAL=<value>
```

状态码：

- `ST=0`：成功
- `ST=1`：参数非法
- `ST=2`：不支持
- `ST=3`：执行失败

状态查询典型返回：

```text
STATUS COMM=<0|1> MODE_RUN=<n> MODE_BOOT=<n> SEND_CUR=<ms> SEND_BOOT=<ms> IMU_TEMP_EN=<0|1> IMU_TEMP_CDEG=<v> UART1_TX=<0|1> POSE_TEST=<0|1> REC_TX=<0|1> ENC_D_MM=<mm> H_MAX_MM=<mm> VER=<version>
```

---

## 8. VOFA+ 输出

USB/UART 当前输出为 `VOFA+ JustFloat`，按顺序发送 8 个 `float`：

1. `x_mm`
2. `y_mm`
3. `yaw_rad`
4. `h_mm`
5. `state`
6. `ax`
7. `ay`
8. `az`

帧格式：

- 数据区：`8 * float = 32 byte`
- 帧尾：`00 00 80 7F`
- 总长度：`36 byte`

`state` 当前用于表示运行状态，至少包含：

- `0.0`：正常更新
- `1.0`：ToF 高度超限，位置冻结

系统上电后延时 `1 s` 再开始输出数据。

---

## 9. 当前实现约束

当前代码按以下原则工作：

- `SPI1` 对应 `X` 方向编码器
- `SPI2` 对应 `Y` 方向编码器
- IMU 与编码器机体系重合
- 世界系位置由 `IMU yaw + 编码器机体系增量` 得到
- IMU 加速度积分速度只参与打滑检测
- `ToF > 150 mm` 时冻结位置更新
- 编码器轮径与最大离地高度支持写入 Flash 保存

---

## 10. 编码说明

当前建议：

- `type_04_407VE_freeRTOS/APP/*`：UTF-8
- `type_04_407VE_freeRTOS/BSP/*`：UTF-8
- `type_04_407VE_freeRTOS/Core/Src/main.c`：UTF-8
- `type_04_407VE_freeRTOS/Core/Src/freertos.c`：UTF-8

如果后续继续加中文注释，统一按 UTF-8 保存，避免再次出现 `???` 或 BOM 导致的 ARMCC5 解析异常。
