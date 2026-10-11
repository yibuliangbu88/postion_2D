# CH32V307 Web Odometry Monitor

## Start

The default UART1 rate is `921600`, 8 data bits, 1 stop bit, no parity. Set the browser to the same rate.

```powershell
cd C:\Users\X15\keil\example\postion\CH32V307-FreeRTOS\tools\web_monitor
py -3 -m http.server 8000
```

Open `http://localhost:8000` in desktop Chrome or Edge, then click the serial connection button. Web Serial requires `localhost` or HTTPS.

The packaged version is `odometry_monitor_package.zip`. The `start_web_monitor.bat` script starts a local server and opens the page automatically.

## Binary Protocol

The firmware sends a fixed 32-byte little-endian frame:

| Bytes | Field |
|---|---|
| 0 | `0xAA` |
| 1 | `0x55` |
| 2-5 | Global X, `float32`, mm |
| 6-9 | Global Y, `float32`, mm |
| 10-13 | Yaw, `float32`, deg |
| 14-17 | Body-frame Vx, `float32`, mm/s |
| 18-21 | Body-frame Vy, `float32`, mm/s |
| 22-25 | Body-frame Ax, `float32`, mm/s2 |
| 26-29 | Body-frame Ay, `float32`, mm/s2 |
| 30 | CRC8 |
| 31 | `0xA5` |

CRC8 is CRC-8/ATM, polynomial `0x07`, initial value `0x00`, calculated over bytes 2-29 only.

For the current upper-computer coordinate convention, the display mapping is:

- Web X = frame Y
- Web Y = frame X
- Web body Vx = frame body Vy
- Web body Vy = frame body Vx
- Web body Ax = frame body Ay
- Web body Ay = frame body Ax
- Web Yaw = frame Yaw

The body-frame speed is provided directly by the encoder calculation. The arrow length at the latest trajectory point is proportional to `sqrt(Vx^2 + Vy^2)`.

## Quick Commands

The page includes shortcuts for all current ASCII commands:

- `STATUS?`
- `SEND_TIME=20ms`
- `COMM=ON`
- `COMM=OFF`
- `POS_CLEAR`
- `MCU_REBOOT`
- `UART1_TX=ON`
- `UART1_TX=OFF`
- `DEBUG_TX=ON`
- `DEBUG_TX=OFF`
- `PLANE_DET=ON`
- `PLANE_DET=OFF`
- `PLANE_IGNORE=ON`
- `PLANE_IGNORE=OFF`
- `POSE_TEST=ON`
- `POSE_TEST=OFF`
- `RECORD_START`
- `RECORD_STOP`
- `ENC_CALI=START`
- `ENC_CALI=CLEAR`
- `ENC_CAL_USE=ON`
- `ENC_CAL_USE=OFF`
- `IMU_CALI=ACC`
- `IMU_CALI=GYRO`
- `IMU_REBOOT`
- `IMU_SAVE`

Parameterized commands can be entered manually, including `ENC_D_MM=60`, `H_MAX_MM=150`, `IMU_TEMP_EN=1`, and `IMU_TEMP_SET=3500`.
