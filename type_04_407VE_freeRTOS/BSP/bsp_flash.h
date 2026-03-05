#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

/*
 * BSP Flash Driver for STM32F407VE (Internal Flash, 512 KB)
 * STM32F407VE 片内 Flash BSP 驱动（512 KB）
 *
 * Notes / 说明:
 * 1) Valid user Flash address range is 0x08000000 ~ 0x0807FFFF.
 *    本模块默认有效地址范围为 0x08000000 ~ 0x0807FFFF。
 * 2) Flash must be erased before programming.
 *    Flash 写入前必须先擦除对应扇区。
 * 3) Flash programming only supports bit transition 1 -> 0.
 *    Flash 编程只支持位从 1 变为 0，不能把 0 直接改回 1。
 */

#ifdef __cplusplus
extern "C" {
#endif

/* Flash address boundaries for STM32F407VE.
 * STM32F407VE 的 Flash 地址边界。 */
#define BSP_FLASH_START_ADDR    (0x08000000U)
#define BSP_FLASH_END_ADDR      (0x0807FFFFU)

/* Check whether an address is within valid Flash range.
 * 检查地址是否位于有效 Flash 范围内。 */
uint8_t BSP_FLASH_IsAddrValid(uint32_t addr);

/* Erase sectors covering [start_addr, end_addr] (inclusive).
 * 擦除覆盖 [start_addr, end_addr]（含端点）的所有扇区。 */
HAL_StatusTypeDef BSP_FLASH_EraseByAddr(uint32_t start_addr, uint32_t end_addr);

/* Write one 32-bit word to Flash.
 * 向 Flash 写入一个 32 位字。 */
HAL_StatusTypeDef BSP_FLASH_WriteWord(uint32_t addr, uint32_t data);

/* Read one 32-bit word from Flash.
 * 从 Flash 读取一个 32 位字。 */
uint32_t BSP_FLASH_ReadWord(uint32_t addr);

/* Write bytes to Flash, supports unaligned address/length.
 * 按字节写入 Flash，支持非 4 字节对齐地址和长度。 */
HAL_StatusTypeDef BSP_FLASH_WriteBytes(uint32_t addr, const uint8_t *buf, uint32_t len);

/* Read bytes from Flash.
 * 从 Flash 读取字节数据。 */
HAL_StatusTypeDef BSP_FLASH_ReadBytes(uint32_t addr, uint8_t *buf, uint32_t len);

/* Write then verify bytes.
 * 写入后进行逐字节校验。 */
HAL_StatusTypeDef BSP_FLASH_WriteBytesVerify(uint32_t addr, const uint8_t *buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* BSP_FLASH_H */
