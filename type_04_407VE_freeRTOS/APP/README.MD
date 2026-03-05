# 多传感器融合任务开发说明（APP）

本文档面向后续联调与二次开发，覆盖以下内容：
- 各任务职责与实现思路
- 通信协议（USB/UART/CAN）与帧格式
- 可直接执行的测试步骤与期望结果

---

## 1. 任务总体架构

系统在 `Core/Src/freertos.c` 中创建 6 个线程：

| 任务名 | 入口函数 | 周期 | 主要职责 |
|---|---|---:|---|
| defaultTask | `StartDefaultTask` | `osDelay(1)` | 初始化 USB 设备栈，保活 |
| IMU_Task | `imu_Task` | 2ms (500Hz) | 读取 DM_IMU，输出姿态/加速度/打滑状态 |
| Mesage_Task | `message_Task` | 主循环+`osDelay(1)` | 解析命令、处理配置、周期发送融合数据 |
| ENCODE_Task | `encode_Task` | 2ms (500Hz) | 读取 AS5048 双编码器，输出位移/速度/加速度 |
| LIDAR_Task | `lidar_Task` | 2ms (500Hz) | 读取 TOF050C，输出离地高度 |
| FUSION_Task | `fusion_Task` | 2ms (500Hz) | 融合 IMU + 编码器 + ToF 输出统一状态 |

默认优先级（见 `freertos.c`）：
- `IMU_Task`、`FUSION_Task`：`osPriorityRealtime`
- `ENCODE_Task`、`LIDAR_Task`：`osPriorityHigh`
- `Mesage_Task`：`osPriorityNormal`

---

## 2. 各任务实现思路

## 2.1 IMU 任务（`IMU_app.c`）

核心思路：
1. 每 2ms 请求 IMU 欧拉角与加速度。
2. 将 IMU 加速度积分得到短时速度估计。
3. 与编码器速度进行加权融合：
   - 正常状态：更信任编码器（`alpha=0.85`）
   - 打滑状态：降低编码器权重（`alpha=0.25`）
4. 用编码器-IMU 加速度差与编码器打滑标志联合判定 `slip_flag`。
5. 输出姿态、融合速度、融合位置、运动状态。

关键阈值：
- 运动判定加速度阈值：`0.15 m/s^2`
- 编码器运动速度阈值：`20 mm/s`
- 打滑加速度差阈值：`1800 mm/s^2`
- IMU 接收超时：`50 ms`

温控接口：
- 支持 `IMU_App_SetTempControl(enable, target_cdeg)`。
- 温度单位：`cdeg = 0.01°C`。
- 范围：`0 ~ 6000 cdeg`。

---

## 2.2 编码器任务（`encode_app.c`）

核心思路：
1. 每 2ms 读取两路 AS5048 绝对角度。
2. 通过回卷修正（half-scale）得到计数增量。
3. 按轮径与标定半径将计数转换为位移（mm）。
4. 使用双编码器夹角模型，将两路位移投影到机体系 `X/Y`。
5. 使用 IMU 航向角将机体系增量旋转到世界系。
6. 差分得到速度、加速度，并与 IMU 加速度比对判定打滑。

默认几何参数：
- 轮径：`70 mm`
- 半径：`35 mm`（两路）
- 编码器夹角：`90°`（可运行时标定）
- 允许夹角范围：`60° ~ 120°`

---

## 2.3 ToF 任务（`lidar_app.c`）

核心思路：
1. 使用 TOF050C（VL6180X）单次测距模式。
2. 轮询 ready 标志，读到新值后做有效性判断（`10~2000 mm`）。
3. 对有效值做一阶低通（指数平滑，`alpha=0.30`）。
4. 超时（默认 10 tick）未就绪则自动重启单次测距流程。

输出字段：
- `raw_distance_mm`
- `filtered_distance_mm`
- `valid`
- `update_tick`
- `sample_count`

---

## 2.4 融合任务（`fusion_app.c`）

核心思路：
1. 读取三路状态：`Encode_App_GetState`、`IMU_App_GetState`、`Lidar_App_GetState`。
2. 使用 ToF 高度误差计算地形补偿系数 `terrain_scale`。
3. 对编码器机体系增量做地形补偿。
4. 使用相邻两帧 IMU 航向角中值进行旋转投影（减少离散旋转误差）。
5. 将机体系增量旋转到世界系并积分为 `pos_world_x/y`。
6. 打滑标志取 `IMU` 与 `Encoder` 的联合结果。

地形补偿参数：
- 参考离地高度：`120 mm`
- 死区：`3 mm`
- 增益：`0.0025`
- 缩放限制：`0.85 ~ 1.15`

---

## 2.5 消息任务（`message_app.c` + `message_Task`）

核心思路：
1. 多通道接收命令：
   - UART1：DMA 空闲中断后由 `Rcv_DealData()` 投递到 `MessageApp_OnUartRx`
   - USB CDC：`CDC_Receive_FS()` 投递到 `MessageApp_OnUsbRx`
   - CAN：`HAL_CAN_RxFifo0MsgPendingCallback` 分发到 `MessageApp_OnCanRx`
2. 统一解析二进制/文本命令，转成内部请求入队。
3. 在任务上下文 `MessageApp_Process()` 执行请求并回 ACK。
4. 周期发送融合数据（受 `SEND_TIME` 与 `COMM_ENABLE` 控制）。
5. USB 通道常驻：周期融合数据会同时通过当前激活通道和 USB 发送。

上电生效策略：
- 模式切换（CAN/UART）写入 Flash，下次上电生效。
- `SEND_TIME` 写入 Flash，下次上电生效。
- `COMM_ENABLE`（周期发送开关）即时生效，并写入 Flash，断电后保持。
- `IMU_TEMP_EN` / `IMU_TEMP_SET` 即时生效，并写入 Flash，断电后保持。

---

## 3. 通信通道与映射

默认映射（见 `message_app.h`）：
- IMU CAN：`CAN1`
- 通信 CAN：`CAN2`
- 通信 UART：`USART1`
- USB：CDC 虚拟串口（常驻）

可改宏：
- `MESSAGE_APP_CAN_PORT_IMU`
- `MESSAGE_APP_CAN_PORT_COMM`

---

## 4. 协议定义（测试重点）

## 4.1 CAN ID

- 控制/命令 ID：`0x321`（`MESSAGE_APP_CAN_SWITCH_STDID`）
- 数据/遥测 ID：`0x322`（`MESSAGE_APP_CAN_DATA_STDID`）

---

## 4.2 二进制命令帧（统一）

格式（8字节）：
- `[0]=0x0F`
- `[1]=0xA5`
- `[2]=CMD`
- `[3..6]=Payload`
- `[7]=0xAA`

命令字定义：
- `0x01`：`COMM_ENABLE`（`data[3]=0/1`）
- `0x02`：`MODE_SWITCH`（`data[3]=1:UART, 2:CAN`）
- `0x03`：`SEND_TIME`（`data[3..6]` little-endian `uint32 ms`）
- `0x04`：`IMU_TEMP_CTRL`（`data[3]=enable`, `data[4..5]=target_cdeg`）
- `0x05`：`GET_STATUS`
- `0x06`：`IMU_CALIB`（`data[3]=1:ACC, 2:GYRO`）
- `0x07`：`IMU_REBOOT`
- `0x08`：`IMU_SAVE_PARAM`
- `0x09`：`MCU_REBOOT`（整机软复位）
- `0x0A`：`UART1_FORCE_TX`（串口1附加周期发送开关）

兼容旧协议：
- CAN `0x321` 且 `byte0` 为模式值（1/2）时，仍支持模式切换。
- 还支持 `0x0F 0x4D mode ... 0xAA` 的旧模式切换帧识别。

---

## 4.3 文本命令（USB/UART/CAN载荷均可）

支持关键字（大小写不敏感）：
- `COMM=ON`
- `COMM=OFF`
- `MODE=UART`
- `MODE=CAN`
- `SEND_TIME=<ms>`
- `IMU_TEMP_EN=<0|1>`
- `IMU_TEMP_SET=<cdeg>`
- `GET=STATUS` 或 `STATUS?`
- `IMU_CALI=ACC`
- `IMU_CALI=GYRO`
- `IMU_REBOOT`
- `IMU_SAVE`
- `MCU_REBOOT` 或 `SYS_REBOOT`
- `UART1_TX=ON` / `UART1_TX=OFF` / `UART1_TX=<0|1>`

---

## 4.4 ACK 回包协议

CAN ACK（8字节，ID=`0x321`）：
- `[0]=0xA5`
- `[1]=cmd`
- `[2]=status`
- `[3]=arg0`
- `[4]=value bit0..7`
- `[5]=value bit8..15`
- `[6]=value bit16..23`
- `[7]=0x5A`

文本 ACK（UART/USB）：
- `ACK CMD=<cmd> ST=<status> ARG=<arg0> VAL=<value>\r\n`

状态码：
- `0`：`OK`
- `1`：`INVALID_PARAM`
- `2`：`UNSUPPORTED`
- `3`：`EXEC_FAIL`

---

## 4.5 状态查询回包（`GET_STATUS`）

CAN 状态帧（ID=`0x321`）：
- `[0]=0x5A`
- `[1]=COMM_ENABLE`（周期发送开关）
- `[2]=MODE_RUN`（当前运行模式）
- `[3]=MODE_BOOT`（下次上电模式）
- `[4]=SEND_CUR low`
- `[5]=SEND_CUR high`
- `[6]=IMU_TEMP_EN`
- `[7]=IMU_TEMP_TARGET_CDEG / 100`（整数摄氏度）

文本状态：
- `STATUS COMM=<0|1> MODE_RUN=<n> MODE_BOOT=<n> SEND_CUR=<ms> SEND_BOOT=<ms> IMU_TEMP_EN=<0|1> IMU_TEMP_CDEG=<v>\r\n`

---

## 4.6 周期融合数据帧（消息任务输出）

发送条件：
- `COMM_ENABLE=1`
- 周期达到 `SEND_TIME`

发送通道：
- 当前激活通道（CAN 或 UART）
- 同时 USB 常驻通道也发送一份相同 payload

CAN 默认 ID：`0x322`

Payload（8字节）定义：
- `[0..1]`：`x_cm`，`int16 little-endian`，`x_mm / 10`
- `[2..3]`：`y_cm`，`int16 little-endian`，`y_mm / 10`
- `[4..5]`：`yaw_cdeg`，`int16 little-endian`，`yaw_deg * 100`
- `[6]`：`slip_flag`
- `[7]`：`motion_state`

饱和处理：
- `x_cm/y_cm/yaw_cdeg` 在打包前钳制到 `[-32768, 32767]`。

---

## 4.7 全部通信命令总表（推荐测试索引）

| CMD | 二进制命令（8B） | 文本命令 | 参数说明 | 生效时机 | 成功反馈 |
|---|---|---|---|---|---|
| `0x01 COMM_ENABLE` | `0F A5 01 <en> 00 00 00 AA` | `COMM=ON` / `COMM=OFF` | `en=0/1` | 立即 + 断电保持 | `ACK CMD=1 ST=0 ...` |
| `0x02 MODE_SWITCH` | `0F A5 02 <mode> 00 00 00 AA` | `MODE=UART` / `MODE=CAN` | `mode=1(UART),2(CAN)` | 下次上电 | `ACK CMD=2 ST=0 ...` |
| `0x03 SEND_TIME` | `0F A5 03 <t0> <t1> <t2> <t3> AA` | `SEND_TIME=<ms>` | `uint32 little-endian`，范围 `1~60000` | 下次上电 | `ACK CMD=3 ST=0 ...` |
| `0x04 IMU_TEMP_CTRL` | `0F A5 04 <en> <lo> <hi> 00 AA` | `IMU_TEMP_EN=<0|1>`、`IMU_TEMP_SET=<cdeg>` | `target_cdeg=0~6000` | 立即 + 断电保持 | `ACK CMD=4 ST=0 ...` |
| `0x05 GET_STATUS` | `0F A5 05 00 00 00 00 AA` | `GET=STATUS` / `STATUS?` | 无 | 立即 | 先 `STATUS`，后 `ACK CMD=5` |
| `0x06 IMU_CALIB` | `0F A5 06 <type> 00 00 00 AA` | `IMU_CALI=ACC` / `IMU_CALI=GYRO` | `type=1(ACC),2(GYRO)` | 立即 | `ACK CMD=6 ST=0 ...` |
| `0x07 IMU_REBOOT` | `0F A5 07 00 00 00 00 AA` | `IMU_REBOOT` | 无 | 立即 | `ACK CMD=7 ST=0 ...` |
| `0x08 IMU_SAVE_PARAM` | `0F A5 08 00 00 00 00 AA` | `IMU_SAVE` | 无 | 立即 | `ACK CMD=8 ST=0 ...` |
| `0x09 MCU_REBOOT` | `0F A5 09 00 00 00 00 AA` | `MCU_REBOOT` / `SYS_REBOOT` | 无 | 立即（ACK后软复位） | `ACK CMD=9 ST=0 ...` 后设备重启 |
| `0x0A UART1_FORCE_TX` | `0F A5 0A <en> 00 00 00 AA` | `UART1_TX=ON/OFF` 或 `UART1_TX=<0|1>` | `en=0/1` | 立即 | `ACK CMD=10 ST=0 ...` |

说明：
- MCU 重启命令会在 ACK 发出后短延时执行 `NVIC_SystemReset()`，主机应准备串口/CAN短暂断连重连。
- `MODE_SWITCH` 与 `SEND_TIME` 为掉电保存参数，重启后读取生效。

---

## 5. 参数与生效时机

| 参数 | 范围 | 生效时机 |
|---|---|---|
| `MODE_SWITCH` | `1(UART)` / `2(CAN)` | 下次上电 |
| `SEND_TIME` | `1~60000 ms` | 下次上电 |
| `COMM_ENABLE` | `0/1` | 立即 + 断电保持 |
| `IMU_TEMP_EN` | `0/1` | 立即 + 断电保持 |
| `IMU_TEMP_SET` | `0~6000 cdeg` | 立即 + 断电保持 |
| `GET_STATUS` | 无参数 | 立即回包 |
| `IMU_CALIB` | `1(ACC)` / `2(GYRO)` | 立即执行 |
| `IMU_REBOOT` | 无参数 | 立即执行 |
| `IMU_SAVE_PARAM` | 无参数 | 立即执行 |
| `MCU_REBOOT` | 无参数 | 立即执行（ACK后重启） |
| `UART1_FORCE_TX` | `0/1` | 立即执行 |

说明：
- USB 不参与 CAN/UART 模式切换，始终可用。

---

## 6. 快速测试用例（建议顺序）

## 6.1 USB 文本联调

1. 查询状态：
   - 发送：`STATUS?`
   - 期望：收到 `STATUS ...` 和 `ACK CMD=5 ST=0 ...`
2. 关闭周期发送：
   - 发送：`COMM=OFF`
   - 期望：`ACK CMD=1 ST=0 ...`
3. 设置下次上电发送周期：
   - 发送：`SEND_TIME=50`
   - 期望：`ACK CMD=3 ST=0 ...`
4. 设置下次上电模式：
   - 发送：`MODE=CAN` 或 `MODE=UART`
   - 期望：`ACK CMD=2 ST=0 ...`
5. 温控设置：
   - 发送：`IMU_TEMP_SET=3500`
   - 期望：`ACK CMD=4 ST=0 ...`
6. 整机重启（谨慎）：
   - 发送：`MCU_REBOOT`
   - 期望：先收到 `ACK CMD=9 ST=0 ...`，随后设备断开并自动重启。

## 6.2 CAN 二进制联调

示例：设置 `COMM_ENABLE=1`
- ID=`0x321`，Data=`0F A5 01 01 00 00 00 AA`
- 期望 ACK（ID=`0x321`）：`A5 01 00 01 01 00 00 5A`

示例：设置 `SEND_TIME=100ms`
- Data=`0F A5 03 64 00 00 00 AA`
- 期望 ACK `cmd=3 status=0`

示例：请求状态
- Data=`0F A5 05 00 00 00 00 AA`
- 期望先收到状态帧（首字节 `0x5A`），再收到 ACK。

示例：整机重启（谨慎）
- Data=`0F A5 09 00 00 00 00 AA`
- 期望收到 `ACK cmd=9 status=0` 后，节点复位并重新上线。

## 6.3 周期融合数据验证

1. 开启周期发送：`COMM=ON`
2. 观察 `0x322`（CAN）或串口/USB payload，按 `X/Y/Yaw/slip/state` 解析。
3. 推动机器人运动，验证：
   - `x_cm/y_cm` 连续变化
   - `yaw_cdeg` 随航向变化
   - 打滑工况下 `slip_flag` 置位

---

## 7. 日志与构建模式

`APP/app_build_config.h`：
- `APP_BUILD_DEBUG`：开启日志
- `APP_BUILD_RELEASE`：关闭日志

`main.c` 中 `fputc()` 已重定向到 USB CDC（受 `APP_LOG_ENABLE` 控制）。

---

## 8. 二次开发建议

1. 如需新增命令，优先在 `MessageApp_ParseControlCommand()` 增加 `CMD`，并在 `MessageApp_Process()` 增加执行分支和 ACK。
2. 如需调整通信拓扑，仅修改 `MESSAGE_APP_CAN_PORT_IMU` / `MESSAGE_APP_CAN_PORT_COMM` 宏。
3. 如需扩展融合输出，先扩展 `fusion_app_state_t`，再同步更新消息任务 `fusion_payload` 打包规则。

---

## 9. 测试脚本（tools）

脚本路径：
- `APP/tools/test_usb_uart.py`
- `APP/tools/test_can.py`

Python 依赖：
- 串口脚本：`pip install pyserial`
- CAN脚本：`pip install python-can`

### 9.1 USB/UART 文本协议脚本

基础回归测试：
```bash
python APP/tools/test_usb_uart.py --port COM7 --baud 115200 --run-basic
```

单条命令测试：
```bash
python APP/tools/test_usb_uart.py --port COM7 --cmd "STATUS?"
python APP/tools/test_usb_uart.py --port COM7 --cmd "SEND_TIME=50" --cmd "MODE=CAN"
python APP/tools/test_usb_uart.py --port COM7 --cmd "MCU_REBOOT"
```

### 9.2 CAN 二进制协议脚本

基础回归测试：
```bash
python APP/tools/test_can.py --interface pcan --channel PCAN_USBBUS1 --bitrate 500000 run-basic
```

常用子命令示例：
```bash
python APP/tools/test_can.py --interface socketcan --channel can0 get-status
python APP/tools/test_can.py --interface socketcan --channel can0 comm --enable on
python APP/tools/test_can.py --interface socketcan --channel can0 set-send-time --ms 100
python APP/tools/test_can.py --interface socketcan --channel can0 set-mode --mode can
python APP/tools/test_can.py --interface socketcan --channel can0 imu-temp --enable 1 --target-cdeg 3500
python APP/tools/test_can.py --interface socketcan --channel can0 mcu-reboot
python APP/tools/test_can.py --interface socketcan --channel can0 monitor --seconds 10
```

---

## 10. 断电保存调试步骤（建议按序执行）

1. 验证当前状态基线：
   - 发送 `STATUS?`（或 CAN `GET_STATUS`）。
   - 记录 `COMM`、`MODE_BOOT`、`SEND_BOOT`、`IMU_TEMP_EN`、`IMU_TEMP_CDEG`。

2. 修改并确认 ACK 成功：
   - `COMM=OFF`
   - `SEND_TIME=50`
   - `MODE=CAN`（或 `MODE=UART`）
   - `IMU_TEMP_SET=3500`
   - 每条命令都确认 `ACK ... ST=0`。

3. 立即生效项在线验证：
   - `COMM=OFF/ON` 后确认周期数据停发/恢复。
   - `IMU_TEMP_EN`、`IMU_TEMP_SET` 后再次 `STATUS?`，检查返回值已更新。

4. 断电重启验证：
   - 手动断电重上电，或执行 `MCU_REBOOT`。
   - 上电后发送 `STATUS?`，对比第2步设置值。

5. 重点判定标准：
   - `MODE_SWITCH` 与 `SEND_TIME`：重启后生效。
   - `COMM_ENABLE` 与 `IMU温控参数`：设置后立即生效，且重启后保持不丢失。
