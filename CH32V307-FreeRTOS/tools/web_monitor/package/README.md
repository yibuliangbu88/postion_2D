# CH32V307 Web Odometry Monitor

## 快速使用

1. 双击 `start_web_monitor.bat`。
2. 浏览器打开后点击“连接串口”。
3. 选择设备对应的 COM 口和波特率。
4. 上位机显示的 X、Y 已按当前坐标定义互换，Yaw 保持原值。

也可以在当前目录执行：

```powershell
py -3 -m http.server 8000
```

然后访问 `http://localhost:8000/odometry_monitor.html`。

要求 Chrome 或 Edge 桌面版，Web Serial 需要 localhost 或 HTTPS。

## 协议

固件发送 16 字节：

`AA 55 | X float32 LE | Y float32 LE | Yaw float32 LE | CRC8 | A5`

网页显示层按当前项目坐标约定读取为：

- 网页 X = 帧中的 Y
- 网页 Y = 帧中的 X
- 网页 Yaw = 帧中的 Yaw

CRC8 为 CRC-8/ATM，计算 Byte2 至 Byte13，多项式 `0x07`，初值 `0x00`。
