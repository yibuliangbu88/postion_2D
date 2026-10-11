# CH32V307 Odometry Monitor

## Protocol

The device sends one fixed 16-byte binary frame on UART1:

```text
Byte 0..1   AA 55
Byte 2..5   global X, little-endian float32, millimetres
Byte 6..9   global Y, little-endian float32, millimetres
Byte 10..13 yaw, little-endian float32, degrees
Byte 14     CRC-8/ATM over Byte 2..13 only, polynomial 0x07, init 0x00
Byte 15     A5
```

The device still accepts ASCII configuration commands terminated by `CR LF`, including `STATUS?`, `SEND_TIME=20ms`, `TX=ON`, `POS_CLEAR`, and `MCU_REBOOT`.

## Run

```powershell
python -m pip install pyserial
python CH32V307-FreeRTOS/tools/pose_monitor.py
```

The monitor shows global X/Y, yaw, XY trajectory, receive rate, CRC/synchronization errors, text acknowledgements, and CSV recording. The baud-rate selector supports 115200, 230400 and 460800.
