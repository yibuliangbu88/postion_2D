# 目录说明

- `ros_noetic_only/`：ROS1 Noetic 独立示例（仅 USB 通信）
- `mcu_comm_c_only/`：给其他单片机用的 CAN/UART API（HAL风格）

## mcu_comm_c_only 文件

- `can_comm_api.c/.h`
- `uart_comm_api.c/.h`

说明：USB 通信由 ROS 示例承担，本目录不再提供单片机 USB API。
