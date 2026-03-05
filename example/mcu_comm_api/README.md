# mcu_comm_api (USB/CAN/UART)

该目录提供与 ROS 无关的纯 C 通信 API，便于移植到其他单片机工程。

## 文件

- `include/usb_comm_api.h`
- `include/can_comm_api.h`
- `include/uart_comm_api.h`
- `include/comm_api_common.h`
- `src/usb_comm_api.c`
- `src/can_comm_api.c`
- `src/uart_comm_api.c`

## 使用方式

1. 在你的 BSP 层实现底层读写回调。
2. 调用 `*_comm_init()` 绑定回调。
3. 调用 `*_comm_send()` / `*_comm_recv()`。

## 例：UART 回调适配（伪代码）

```c
static int32_t my_uart_write(const uint8_t *data, uint16_t len, uint32_t timeout_ms, void *ctx)
{
  (void)ctx;
  return HAL_UART_Transmit(&huart1, (uint8_t *)data, len, timeout_ms) == HAL_OK ? (int32_t)len : -1;
}

static int32_t my_uart_read(uint8_t *data, uint16_t max_len, uint32_t timeout_ms, void *ctx)
{
  (void)ctx;
  return HAL_UART_Receive(&huart1, data, max_len, timeout_ms) == HAL_OK ? (int32_t)max_len : -1;
}
```
