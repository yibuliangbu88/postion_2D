# CH32V307 里程计网页上位机

该目录为 CH32V307 里程计 V2 二进制协议的 Web Serial 上位机。

## 协议约束

控制链路只使用 V2 二进制帧，不发送也不接受 ASCII 配置命令。快捷按钮直接按照命令 ID 和 32 位 VALUE 生成 15 字节命令帧，手动发送区只接受完整 HEX 帧，并在发送前检查帧头、版本、类型、长度、CRC16 和帧尾。

## 功能

- 解析 38 字节定点遥测帧
- 显示全局 X、Y、Yaw、机体速度和加速度
- 校验 CRC-16/CCITT-FALSE，统计序号和丢帧
- 绘制全局轨迹和机体坐标系
- 通过快捷按钮生成 V2 配置命令
- 发送经过校验的完整 HEX 命令帧
- 解析 16 字节 ACK 和 61 字节状态应答
- 导出 CSV 数据

## 使用

运行：

```powershell
./start_web_monitor.ps1
```

访问 `http://localhost:8000/odometry_monitor.html`，选择 `921600` 波特率并连接串口。常用操作直接点击快捷按钮；需要手动发送时，应在输入框中填写完整的 15 字节 V2 HEX 命令帧。

完整字段、命令 ID、ACK 状态和 CRC 定义见 `PROTOCOL.md`。

## 文件

- `odometry_monitor.html`：内联 CSS/JS 的单文件版本
- `index.html`：开发版页面
- `styles.css`：样式
- `app.js`：协议解析、绘图和串口控制
- `PROTOCOL.md`：通信协议
