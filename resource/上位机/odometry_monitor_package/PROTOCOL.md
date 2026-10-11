# CH32V307 里程计通信协议 V2

## 1. 串口参数

```text
USART1
921600 baud
8 data bits
1 stop bit
no parity
no flow control
little-endian
```

V2 协议的遥测、配置命令、ACK 和状态应答均使用二进制帧。所有多字节整数均按小端序发送。

## 2. 通用帧结构

| Byte | 长度 | 字段 | 说明 |
|---:|---:|---|---|
| 0 | 1 | HEAD0 | 固定 `0xAA` |
| 1 | 1 | HEAD1 | 固定 `0x55` |
| 2 | 1 | VERSION | 固定 `0x02` |
| 3 | 1 | TYPE | `0x01` 遥测，`0x10` 命令，`0x11` ACK，`0x12` 状态 |
| 4 | 1 | PAYLOAD_LEN | 从 Byte 5 开始、CRC 之前的字节数 |
| 5... | N | PAYLOAD | 各帧类型定义的载荷 |
| 倒数第 3-2 字节 | 2 | CRC16 | CRC-16/CCITT-FALSE，低字节先发 |
| 最后 1 字节 | 1 | TAIL | 固定 `0xA5` |

总帧长为 `PAYLOAD_LEN + 8`。CRC 校验范围从 `VERSION` 开始，到载荷最后一个字节结束，不包含帧头、CRC 字段和帧尾。

## 3. 里程计遥测帧

`TYPE=0x01`，`PAYLOAD_LEN=30`，固定 38 字节。

| Byte | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 5-6 | 2 | `uint16 LE` | SEQ | 遥测序号 |
| 7-10 | 4 | `int32 LE` | GLOBAL_X_Q01MM | 全局 X，原始值 / 100，单位 mm |
| 11-14 | 4 | `int32 LE` | GLOBAL_Y_Q01MM | 全局 Y，原始值 / 100，单位 mm |
| 15-18 | 4 | `int32 LE` | YAW_MDEG | 航向角，原始值 / 1000，单位 deg |
| 19-22 | 4 | `int32 LE` | BODY_VX | 编码器机体 Vx，原始值 / 1000，单位 mm/s |
| 23-26 | 4 | `int32 LE` | BODY_VY | 编码器机体 Vy，原始值 / 1000，单位 mm/s |
| 27-30 | 4 | `int32 LE` | BODY_AX | 编码器机体 Ax，原始值 / 1000，单位 mm/s² |
| 31-34 | 4 | `int32 LE` | BODY_AY | 编码器机体 Ay，原始值 / 1000，单位 mm/s² |
| 35-36 | 2 | `uint16 LE` | CRC16 | 校验 Byte 2-34 |
| 37 | 1 | `uint8` | TAIL | `0xA5` |

## 4. 配置命令帧

`TYPE=0x10`，`PAYLOAD_LEN=7`，固定 15 字节。

| Byte | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 5-6 | 2 | `uint16 LE` | SEQ | 主控生成的命令序号，ACK 原样回显 |
| 7 | 1 | `uint8` | CMD | 命令 ID |
| 8-11 | 4 | `uint32 LE` | VALUE | 命令参数，无参数命令填 0 |
| 12-13 | 2 | `uint16 LE` | CRC16 | 校验 Byte 2-11 |
| 14 | 1 | `uint8` | TAIL | `0xA5` |

### 命令 ID

| CMD | 命令 | VALUE 定义 |
|---:|---|---|
| `0x01` | COMM_ENABLE | 0=关闭，1=开启 |
| `0x02` | RESERVED | UART-only firmware returns `UNSUPPORTED` |
| `0x03` | SEND_TIME | 发送周期，单位 ms |
| `0x04` | IMU_TEMP_CTRL | bit31=使能，bit15:0=目标温度，单位 0.01°C |
| `0x05` | GET_STATUS | 0 |
| `0x06` | IMU_CALIB | 1=加速度计标定，2=陀螺仪标定 |
| `0x07` | IMU_REBOOT | 0 |
| `0x08` | IMU_SAVE_PARAM | 0 |
| `0x09` | MCU_REBOOT | 0 |
| `0x0A` | UART1_FORCE_TX | 0=关闭，1=开启 |
| `0x0B` | POSE_TEST | 0=关闭，1=开启 |
| `0x0C` | RECORD_START | 0 |
| `0x0D` | RECORD_STOP | 0 |
| `0x0E` | POS_CLEAR | 0 |
| `0x0F` | ENC_WHEEL_DIAMETER | 轮径，单位 mm |
| `0x10` | TOF_MAX_HOLD_HEIGHT | 最大保持高度，单位 mm |
| `0x11` | PLANE_DETECT_ENABLE | 0=关闭，1=开启 |
| `0x12` | PLANE_IGNORE | 0=恢复，1=忽略 |
| `0x13` | ENC_CALIB | 1=开始标定，2=清除标定 |
| `0x14` | ENC_CAL_USE | 0=停用，1=使用 |
| `0x15` | DEBUG_TX | 0=关闭，1=开启 |

## 5. ACK 帧

`TYPE=0x11`，`PAYLOAD_LEN=8`，固定 16 字节。

| Byte | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 5-6 | 2 | `uint16 LE` | SEQ | 回显命令序号 |
| 7 | 1 | `uint8` | CMD | 回显命令 ID |
| 8 | 1 | `uint8` | STATUS | 0=成功，1=参数错误，2=不支持，3=执行失败 |
| 9-12 | 4 | `uint32 LE` | VALUE | 实际生效值或返回值 |
| 13-14 | 2 | `uint16 LE` | CRC16 | 校验 Byte 2-12 |
| 15 | 1 | `uint8` | TAIL | `0xA5` |

## 6. 状态应答帧

收到 `GET_STATUS` 后，设备先发送 `TYPE=0x12` 状态帧，再发送对应 ACK。状态帧 `PAYLOAD_LEN=53`，固定 61 字节。

| Byte | 字段 | 类型/单位 |
|---:|---|---|
| 5-6 | SEQ | `uint16 LE`，回显请求序号 |
| 7 | COMM_ENABLE | `uint8` |
| 8 | MODE_RUN | `uint8`, fixed at 1 (UART), retained for frame compatibility |
| 9 | MODE_BOOT | `uint8`, fixed at 1 (UART), retained for frame compatibility |
| 10-13 | SEND_CURRENT | `uint32 LE`，ms |
| 14-17 | SEND_BOOT | `uint32 LE`，ms |
| 18 | IMU_TEMP_ENABLE | `uint8` |
| 19-20 | IMU_TEMP_TARGET | `uint16 LE`，0.01°C |
| 21 | UART1_FORCE_TX | `uint8` |
| 22 | POSE_TEST | `uint8` |
| 23 | RECORD_TX | `uint8` |
| 24 | DEBUG_TX | `uint8` |
| 25 | PLANE_DETECT | `uint8` |
| 26 | PLANE_IGNORE | `uint8` |
| 27-28 | ENC_DIAMETER | `uint16 LE`，mm |
| 29-30 | TOF_MAX_HEIGHT | `uint16 LE`，mm |
| 31 | ENC_CAL_USE | `uint8` |
| 32 | ENC_CAL_VALID_MASK | `uint8` |
| 33-36 | CFG_SEQ | `uint32 LE`, latest Flash configuration log sequence |
| 37 | CFG_WRITABLE | `uint8`, 1=writable; 0=rebuild/write fault |
| 38-41 | CFG_SAVE_FAIL | `uint32 LE`, save failures since boot |
| 42-45 | FLASH_LAST_STATUS | `uint32 LE`, low-level Flash return status |
| 46-49 | FLASH_STATR | `uint32 LE`, Flash status register snapshot |
| 50-53 | FLASH_ADDR | `uint32 LE`, last erase/program address |
| 54-57 | FLASH_READBACK | `uint32 LE`, last readback value |
| 58-59 | CRC16 | covers Byte 2-57 |
| 60 | TAIL | `0xA5` |

## 7. CRC16 参数

```text
Name    : CRC-16/CCITT-FALSE
Poly    : 0x1021
Init    : 0xFFFF
RefIn   : false
RefOut  : false
XorOut  : 0x0000
Storage : low byte first
```

## 8. 命令示例

以下示例均为可以直接发送的完整 V2 HEX 帧，SEQ 依次为 1、2、3、4、5：

```text
CMD 0x05 VALUE 0     AA 55 02 10 07 01 00 05 00 00 00 00 63 30 A5
CMD 0x03 VALUE 20    AA 55 02 10 07 02 00 03 14 00 00 00 32 F4 A5
CMD 0x01 VALUE 1     AA 55 02 10 07 03 00 01 01 00 00 00 32 AF A5
CMD 0x0E VALUE 0     AA 55 02 10 07 04 00 0E 00 00 00 00 3B A5 A5
CMD 0x09 VALUE 0     AA 55 02 10 07 05 00 09 00 00 00 00 8E 7A A5
```

注意：倒数第二个示例中 CRC 高字节和帧尾都恰好为 `0xA5`，这是合法数据，不应按单个字节判断帧结束，必须使用 `PAYLOAD_LEN + 8` 确定总帧长。

## 9. 协议唯一性

Firmware communication is UART-only. It accepts only V2 binary command frames; CAN, USB, runtime peripheral selection, ASCII commands and legacy protocols are unsupported. Web quick controls generate V2 frames directly.
